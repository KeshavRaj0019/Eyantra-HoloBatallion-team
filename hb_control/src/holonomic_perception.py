#!/usr/bin/env python3

"""
This Python file runs a ROS 2 node named localization_node which publishes the position of crates and a holonomic drive robot.
This node subscribes to the following topics:
 SUBSCRIPTIONS
 /camera/image_raw
 /camera/camera_info
 /crates_pose
 /bot_pose
"""
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from hb_interfaces.msg import Pose2D, Poses2D

class PoseDetector(Node):
    def __init__(self):
        super().__init__('localization_node')
        
        # Initialize CvBridge for image conversion
        self.bridge = CvBridge()
        self.corner_pixels = {}   # {marker_id: (x, y)}
        self.corner_world = {
            1: (25, 25),
            3: (2413.4, 25),
            5: (25, 2413.4),
            7: (2413.4, 2413.4)
        }
        
        # ---------- PARAMETERS ----------
        self.crates_marker_length = 0.05  # Set marker size in meters
        self.bots_marker_length = 0.05    # Set bot marker size in meters
        self.aruco_dict_name = 'DICT_4X4_50'  # Choose ArUco dictionary
        self.bot_height = 125.0  # height of bot in mm
        self.crate_height = 70.0  # height of crate in mm
        self.camera_height = 2438.4  # height of camera in mm
        
        # ---------- TOPICS ----------
        self.image_sub = self.create_subscription(Image, "/image_raw", self.image_callback, 10)
        self.crate_poses_pub = self.create_publisher(Poses2D, '/crate_pose', 10)
        self.bot_poses_pub = self.create_publisher(Poses2D, '/bot_pose', 10)
        
        # ---------- CAMERA PARAMETERS ----------
        self.camera_matrix = np.array([
            [1030.4890823364258, 0, 960],
            [0, 1030.489103794098, 540],
            [0, 0, 1]
        ], dtype=np.float32)  # load camera intrinsics (3x3 matrix)
        self.dist_coeffs =np.zeros((1, 5))    # load distortion coefficients (1x5 array)
        
        # ---------- IMAGE MATRICES ----------
        self.pixel_matrix = []  # derive pixel points matrix [[x1,y1], [x2,y2], ...]
        self.world_matrix = []  # derive world points matrix [[x1,y1], [x2,y2], ...]
        self.H_matrix = None    # compute homography matrix using cv2.findHomography
        
        # ---------- ARUCO SETUP ----------
        # Initialize ArUco detector
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco_params.adaptiveThreshWinSizeMin = 3
        self.aruco_params.adaptiveThreshWinSizeMax = 35
        self.aruco_params.adaptiveThreshWinSizeStep = 10
        self.aruco_params.minMarkerPerimeterRate = 0.03
        self.aruco_params.maxMarkerPerimeterRate = 4.0
        self.aruco_params.polygonalApproxAccuracyRate = 0.03
        self.aruco_params.minCornerDistanceRate = 0.05
        self.aruco_params.minDistanceToBorder = 1
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        
        self.get_logger().info('PoseDetector initialized')

    def pixel_to_world(self, pixel_x, pixel_y):
        """
        - Calculate the H_matrix using: use cv2.findHomography
        - Convert the pixel coordinates into real world coordinates using: cv2.perspectiveTransform(src_pts, self.H_matrix)
        """
        # Implement pixel to world coordinate conversion
        # Step 1: Ensure H_matrix is computed
        # Step 2: Create pixel point in correct format for cv2.perspectiveTransform
        # Step 3: Apply transformation and return world coordinates
        if self.H_matrix is not None:
            pixel_point = np.array([[[pixel_x, pixel_y]]], dtype=np.float32)
            world_point = cv2.perspectiveTransform(pixel_point, self.H_matrix)
            return world_point[0][0][0], world_point[0][0][1]
        

        return None, None

    def image_callback(self, msg):
        """
        Callback function for the image subscriber.
        Main Steps:
        1) Convert ROS Image -> cv image using CvBridge
        2) Undistort the image using camera intrinsics
        3) Detect all the markers in the world (cv2.aruco.drawDetectedMarkers)
        4) Derive the Pixel Matrix and the World Matrix using Corner Markers
        5) Compute the Homography Matrix (cv2.findHomography)
        5) Convert center pixel of crates marker and bot markers to world coordinates
        6) Using OpenCV calculate the yaw angle of each marker (cv2.aruco.estimatePoseSingleMarkers)
        7) Convert the yaw angle as per the new coordinate system
        8) Publish the bot pose and crate poses using the given custom message typ
        """
        try:
            # Step 1: Convert ROS Image -> cv image using CvBridge
            # Use self.bridge.imgmsg_to_cv2() to convert ROS image to OpenCV format
            self.cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            # Step 2: Undistort the image using camera intrinsics
            # Use cv2.undistort() with camera_matrix and dist_coeffs
            # Convert to grayscale for marker detection
            undistorted_image = cv2.undistort(self.cv_image, self.camera_matrix, self.dist_coeffs, None, self.camera_matrix)
            
            gray_image = cv2.cvtColor(undistorted_image, cv2.COLOR_BGR2GRAY)
            
            # Step 3: Detect all the markers in the world
            # Use self.detector.detectMarkers() to find ArUco markers
            # Use cv2.aruco.drawDetectedMarkers() to visualize detected markers


            corners, ids, rejected = self.detector.detectMarkers(gray_image)
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(undistorted_image, corners, ids)
                for i, marker_id in enumerate(ids.flatten()):
                    if marker_id in self.corner_world:
                        center_px = np.mean(corners[i][0], axis=0)
                        self.corner_pixels[marker_id] = center_px
            
            # Step 4: Derive the Pixel Matrix and the World Matrix using Corner Markers
            # Identify corner markers (IDs 1, 3, 5, 7)
            # Extract their pixel coordinates and map to known world coordinates
            corner_marker_size = 50
            if ids is not None:
                for i, marker_id in enumerate(ids.flatten()):
                    # self.get_logger().info(f"Detected marker ID: {marker_id}")
                    if marker_id in [1, 3, 5, 7]:  # Corner markers
                        marker_center_px = np.mean(corners[i][0], axis=0)  # (x,y) center of marker
                        self.pixel_matrix.append(marker_center_px)
                        if marker_id == 1:
                            self.world_matrix.append([corner_marker_size/2,corner_marker_size/2])
                        elif marker_id == 3:
                            self.world_matrix.append([2438.4-(corner_marker_size/2), corner_marker_size/2])
                        elif marker_id == 5:
                            self.world_matrix.append([corner_marker_size/2, 2438.4-(corner_marker_size/2)])
                        elif marker_id == 7:
                            self.world_matrix.append([2438.4-(corner_marker_size/2), 2438.4-(corner_marker_size/2)])
            
            # Step 5: Compute the Homography Matrix
            # Use cv2.findHomography() with pixel and world points
            # pixel_matrix = np.array(self.pixel_matrix, dtype=np.float32)
            # world_matrix = np.array(self.world_matrix, dtype=np.float32)
            # if self.H_matrix is None and len(self.pixel_matrix) == 4:
            #     self.H_matrix, _ = cv2.findHomography(pixel_matrix, world_matrix)
            # if self.H_matrix is None:
            #     self.get_logger().warning('Homography matrix could not be computed.')
            #     return  
            
            if self.H_matrix is None and len(self.corner_pixels) == 4:
                pixel_pts = []
                world_pts = []

                for mid in [1, 3, 5, 7]:
                    pixel_pts.append(self.corner_pixels[mid])
                    world_pts.append(self.corner_world[mid])

                pixel_pts = np.array(pixel_pts, dtype=np.float32)
                world_pts = np.array(world_pts, dtype=np.float32)

                self.H_matrix, _ = cv2.findHomography(pixel_pts, world_pts)
                self.get_logger().info("Homography COMPUTED successfully")
            if self.H_matrix is None:
                self.get_logger().warning('Waiting for all corner markers.')

            # map the image center
            # img_cx, img_cy = undistorted_image.shape[1]//2, undistorted_image.shape[0]//2
            # wx, wy = self.pixel_to_world(img_cx, img_cy)
            # self.get_logger().info(f"image center {img_cx, img_cy} -> world {wx, wy}")z
            # If homography matrix is None, return


            
            # Step 6: Convert center pixel of markers to world coordinates
            # For each detected marker (excluding corner markers):
            #       - Calculate center pixel coordinate
            #       - Use pixel_to_world() to convert to world coordinates
            bot_poses = []
            crate_poses = []
            if ids is not None: 
                for i, marker_id in enumerate(ids.flatten()):
                    if marker_id not in [1, 3, 5, 7]:  # Exclude corner markers
                        corner = corners[i][0]
                        center_pixel_x = int(np.mean(corner[:, 0]))
                        center_pixel_y = int(np.mean(corner[:, 1]))
                        world_x, world_y = self.pixel_to_world(center_pixel_x, center_pixel_y)
                        z_scaling_factor = 0.947
                        world_x = 1219.2 + ((world_x-1219.2)*z_scaling_factor)
                        world_y = 1219.2 + ((world_y-1219.2)*z_scaling_factor)
                        if world_x is not None and world_y is not None:
                            if marker_id in [0,2,4]:  # Bot markers
                                bot_poses.append({'id': int(marker_id), 'x': world_x, 'y': world_y, 'w': 0.0})
                            else:  # Crate markers
                                crate_poses.append({'id': int(marker_id), 'x': world_x, 'y': world_y, 'w': 0.0})  


            # Step 7: Calculate yaw angle of each marker
            # Use cv2.aruco.estimatePoseSingleMarkers() or any other method to get rotation vectors
            # If you are going ahead with it, convert rotation vector to rotation matrix using cv2.Rodrigues()
            # Extract yaw angle from rotation matrix
            
            if ids is not None:
                for i, marker_id in enumerate(ids.flatten()):
                    img_points = np.array(corners[i][0], dtype=np.float32)

                    # Define 3D points of the marker in its own coordinate frame
                    half_len = self.bots_marker_length / 2.0
                    obj_points = np.array([
                        [-half_len,  half_len, 0.1],
                        [ half_len,  half_len, 0.1],
                        [ half_len, -half_len, 0.1],
                        [-half_len, -half_len, 0.1]
                    ], dtype=np.float32)

                    # Estimate pose using PnP
                    success, rvec, tvec = cv2.solvePnP(
                        obj_points,
                        img_points,
                        self.camera_matrix,
                        self.dist_coeffs
                    )
                    if success:
                        # H maps world XY → pixel
                        # Compute rotation (R) and translation (t) of camera w.r.t world
                        H = self.H_matrix
                        H1 = H[:,0]
                        H2 = H[:,1]
                        H3 = H[:,2]

                        # Scale factor
                        lambda_ = 1 / np.linalg.norm(np.linalg.inv(self.camera_matrix) @ H1)
                        r1 = lambda_ * np.linalg.inv(self.camera_matrix) @ H1
                        r2 = lambda_ * np.linalg.inv(self.camera_matrix) @ H2
                        r3 = np.cross(r1, r2)
                        t = lambda_ * np.linalg.inv(self.camera_matrix) @ H3

                        R_wc = np.column_stack((r1, r2, r3))  # rotation from world -> camera
                        t_wc = t.reshape(3,1)
                        # Marker position in camera frame
                        p_cam = tvec  # 3x1

                        # World coordinates: p_world = R_wc.T @ (p_cam - t_wc)
                        p_world = R_wc.T @ (p_cam - t_wc)
                        world_x, world_y, world_z = p_world.flatten()
                        # pixel_point = np.array([[[world_x, world_y]]], dtype=np.float32)
                        # world_point = cv2.perspectiveTransform(pixel_point, self.H_matrix)

                        # Convert rotation vector to matrix
                        rotation_matrix, _ = cv2.Rodrigues(rvec)
                        # Extract yaw (rotation about Z)
                        yaw = math.atan2(rotation_matrix[1, 0], rotation_matrix[0, 0])
                        yaw_deg = math.degrees(yaw)
                        if yaw_deg<0:
                            yaw_deg+=360
                            
                        # if marker_id not in [1, 3, 5, 7]:  # Exclude corner markers
                        #     if world_x is not None and world_y is not None:
                        #         if marker_id == 9:  # Bot markers
                        #             bot_poses.append({'id': int(marker_id), 'x': world_x, 'y': world_y, 'w': yaw_deg})
                        #         else:  # Crate markers
                        #             crate_poses.append({'id': int(marker_id), 'x': world_x, 'y': world_y, 'w': yaw_deg})
                        
                        if marker_id in [0,2,4]:  # Bot markers
                            for pose in bot_poses:
                                if pose['id'] == marker_id:
                                    pose['w'] = yaw_deg
                        else:  # Crate markers
                            for pose in crate_poses:
                                if pose['id'] == marker_id:
                                    pose['w'] = yaw_deg

            
            # Step 8: Separate and publish poses
            # Create separate dictionaries for bot_poses and crate_poses
            # Call publish_crate_poses() and publish_bot_poses()

            self.publish_crate_poses(crate_poses)
            self.publish_bot_poses(bot_poses)

            # Optional: Visualize the detected markers and their axes
            # for i in range(len(ids)):
            #     cv2.aruco.drawAxis(undistorted_image, self.camera_matrix
            #                        , self.dist_coeffs, rvecs[i], tvecs[i], 0.1)
            
            # Display the image with detected markers
            cv2.imshow('Detected Markers', undistorted_image)
            cv2.waitKey(1)
            
    
            
        except Exception as e:
            self.get_logger().error(f'Error processing image: {str(e)}')

    def publish_crate_poses(self, poses):
        """
        - Convert python pose dictionary -> message (Poses2D)
        - self.crate_poses_pub.publish(msg)
        """
        # Create Poses2D message
        # For each pose in poses list:
        #       - Create Pose2D message
        #       - Set id, x, y, w fields
        #       - Append to poses message
        # Publish the message
        poses_msg = Poses2D()
        
        for pose in poses:
            crate_pose = Pose2D()
            crate_pose.id = pose['id']
            crate_pose.x = float(pose['x'])
            crate_pose.y = float(pose['y'])
            crate_pose.w = float(pose['w'])
            poses_msg.poses.append(crate_pose)

        self.crate_poses_pub.publish(poses_msg)


    def publish_bot_poses(self, poses):
        poses_msg = Poses2D()
        
        for pose in poses:
            bot_pose = Pose2D()
            bot_pose.id = pose['id']
            bot_pose.x = float(pose['x'])
            bot_pose.y = float(pose['y'])
            bot_pose.w = float(pose['w'])
            poses_msg.poses.append(bot_pose)

        self.bot_poses_pub.publish(poses_msg)

def main(args=None):
    rclpy.init(args=args)
    pose_detector = PoseDetector()
    try:
        rclpy.spin(pose_detector)
    except KeyboardInterrupt:
        pass
    finally:
        pose_detector.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()