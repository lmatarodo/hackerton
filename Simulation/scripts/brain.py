#!/usr/bin/env python3

import rospy
import numpy as np

from database import Database
from ackermann_msgs.msg import AckermannDrive
from parameter_list import Param
from debug import BrainLogger


param = Param()


class Brain():
    def __init__(self, db=Database, map_number=int):
        self.db = db
        self.state = "cruise"       # cruise -> stop -> go
        self.go_start_time = None   # GREEN 직후 가속 램프 타이머
        self.path_wait_start = None

    def pure_pursuit(self, pose, path, lookahead=1.0, target_speed=2.0):
        """
        간단 Pure Pursuit: path는 [[x,y], ...], pose = [x, y, yaw_deg]
        """
        if len(path) < 2:
            return 0.0, target_speed

        pts = np.array(path)
        px, py, yaw_deg = pose
        yaw = np.deg2rad(yaw_deg)

        # 최근접점 찾기
        dists = np.hypot(pts[:, 0] - px, pts[:, 1] - py)
        nearest_idx = int(np.argmin(dists))

        # 룩어헤드 이상 떨어진 점 찾기
        target_idx = nearest_idx
        for i in range(nearest_idx, len(pts)):
            if np.hypot(pts[i, 0] - px, pts[i, 1] - py) >= lookahead:
                target_idx = i
                break
        target = pts[target_idx]

        dx = target[0] - px
        dy = target[1] - py
        heading = np.arctan2(dy, dx)
        alpha = np.arctan2(np.sin(heading - yaw), np.cos(heading - yaw))  # wrap

        ld = max(np.hypot(dx, dy), 1e-3)
        L = param.WHEELBASE
        delta = np.arctan2(2 * L * np.sin(alpha), ld)

        # 조향이 커질수록 속도 낮추기
        speed_cmd = target_speed * np.exp(-2.0 * abs(delta))

        return delta, speed_cmd
    
    def main(self):
        '''
        # 1. 라이다 데이터를 받아오는 방법
        lidar_data = self.db.lidar_data

        # 2. 차량 위치를 받아오는 방법
        pose_data = self.db.pose_data [x, y, yaw(degree)]

        # 3-1. 전역 경로 (Global Path)를 받아오는 방법
        global_path = self.db.global_path 
        [[x1, y1], [x2, y2], ...]
        # 3-2. 리스폰 신호를 받아오는 방법
        respawn = self.db.respawn
        (True, False)

        # 4. 현재 미션을 확인하는 방법
        curr_mission = self.db.current_mission
        (정지선 : STOP_LINE = 2)
        (주차 : PARKING_SPOT = 1)

        # 각 미션에 필요한 데이터를 받아오는 방법
        
        # 5-1. 신호등 정보를 얻어오는 방법
        remaining_time = self.db.traffic_remaining_time (남은 시간)
        traffic_light = self.db.traffic_light
        (GREEN, RED)

        # 6-1. 주차 공간에 대한 정보를 얻어오는 방법
        parking_info = self.db.parking_list
            [x, y, yaw, num]
            (x : x 방향 상대 좌표 차이)
            (y : y 방향 상대 좌표 차이)
            (yaw : 주차 공간 방향 차이)
            (num : 주차 공간의 번호)
        
        # 최종적으로 차량의 각도와 속도 결정
        return angle, speed
        '''
        #=======================수정금지=======================
        lidar_data = self.db.lidar_data
        pose_data = self.db.pose_data
        global_path = self.db.global_path
        if len(global_path) == 0:
            if self.path_wait_start is None:
                self.path_wait_start = rospy.Time.now().to_sec()
                rospy.logwarn("Waiting for global path...")
            elif rospy.Time.now().to_sec() - self.path_wait_start > 2.0:
                rospy.logwarn("No global path; running without path.")
        else:
            self.path_wait_start = None
        respawn = self.db.respawn
        curr_mission = self.db.current_mission
        remaining_time = self.db.traffic_remaining_time
        traffic_light = self.db.traffic_light
        parking_info = self.db.parking_list
        #=====================================================
        # 아래에 코드 작성
        """
        Determine the angle & speed
        angle(rad) : -0.5 ~ +0.5 (시계 방향-  반시계 방향+)
        speed(m/s) : 0 ~ 4       (음수면 후진)     
        """
        angle = 0.0
        speed = 4.0

        #------------------ Traffic light first (정지선 우선 구현) ------------------#
        # RED이거나 남은 시간이 있으면 정지
        if traffic_light == "RED" or remaining_time > 0:
            self.state = "stop"
            self.go_start_time = None
            speed = 0.0
        else:
            # GREEN 상태
            if self.state == "stop":
                # 방금 GREEN으로 바뀐 경우 서서히 가속
                self.state = "go"
                self.go_start_time = rospy.Time.now().to_sec()
            if self.state == "go" and self.go_start_time is not None:
                elapsed = rospy.Time.now().to_sec() - self.go_start_time
                speed = min(2.0, 0.5 + 0.5 * elapsed)  # 0.5 -> 2.0 m/s 램프업
            else:
                # 기본 순항 속도
                speed = 2.0

        # respawn 신호가 들어오면 즉시 정지
        if respawn:
            speed = 0.0

        #------------------ 글로벌 경로 추종 (Pure Pursuit) ------------------#
        if speed > 0.0 and len(global_path) >= 2:
            pp_angle, pp_speed = self.pure_pursuit(
                pose=pose_data,
                path=global_path,
                lookahead=1.0,
                target_speed=speed
            )
            angle = pp_angle
            speed = min(speed, pp_speed)

        # 출력 제한
        angle = np.clip(angle, -0.5, 0.5)
        speed = np.clip(speed, -0.1, 4.0)


        #=====================================================
        # Return angle & speed
        return angle, speed

def shutdown_handler(control_pub):
    rospy.loginfo("Shutting down... Publishing stop command.")
    stop_msg = AckermannDrive()  
    stop_msg.speed = 0
    stop_msg.steering_angle = 0
    for _ in range(5): 
        control_pub.publish(stop_msg)
        rospy.sleep(0.1)  

if __name__ == "__main__":
    db = Database(lidar=True)
    test_brain = Brain(db)
    rate = rospy.Rate(param.thread_rate)
    control_pub = rospy.Publisher('/drive', AckermannDrive, queue_size=1)
    logger = BrainLogger(test_brain)

    # brain.py 종료시 차량을 정지시키는 코드. 수정X
    rospy.on_shutdown(lambda: shutdown_handler(control_pub))

    while not rospy.is_shutdown():
        car_angle, car_speed = test_brain.main()
        motor_msg = AckermannDrive()
        motor_msg.steering_angle = car_angle
        motor_msg.speed = car_speed
        control_pub.publish(motor_msg)

        # 라이다/경로가 준비되기 전에는 로거를 건너뛰어 크래시를 방지
        try:
            if test_brain.db.lidar_data is not None:
                logger.log_data()
        except Exception as e:
            rospy.logwarn(f"Logger skipped: {e}")
        
        rate.sleep()
