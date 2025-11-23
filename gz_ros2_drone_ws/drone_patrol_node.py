import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry            
import math
from tf_transformations import euler_from_quaternion
from ros2_aruco_interfaces.msg import ArucoMarkers
import csv
from pathlib import Path

class DronePatrol(Node):
    def __init__(self):
        super().__init__('drone_patrol_commander')
        
        # 1. 속도 제어 발행 
        self.vel_pub = self.create_publisher(Twist, '/X4/cmd_vel', 10)
        # Twist : linear(x, y, z) + angular(roll, pitch, yaw)
        # 10 -> 큐 사이즈 : 버퍼 크기. 메시지를 한 번에 최대 10개까지 임시 저장할 수 있음

        # 2. ArUco 마커 인식 결과 구독 + 마지막 좌표 저장/발행
        self.aruco_sub = self.create_subscription(
            ArucoMarkers,
            '/aruco_markers',
            self.aruco_callback,
            10
        )
        self.last_marker_pub = self.create_publisher(PoseStamped, '/aruco_last_detection', 10)
        self.last_marker_pose = None
        self.csv_path = Path(__file__).parent / "aruco_detections.csv"
        # CSV 헤더를 한 번만 작성
        if not self.csv_path.exists():
            with self.csv_path.open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(["marker_id", "x", "y", "z", "stamp_sec", "stamp_nanosec"])

        # 5. 순회 경로 정의 (X, Y, Z, 도착 후 추가 Yaw 회전량)
        # 선반 높이(약 3.75m)를 피하기 위해 Z=4.0m로 유지, 선반 열을 피하면서 ArUco 위치 근처 경로
        self.waypoints = [
            {'x': 0.0,   'y': -18.0, 'z': 4.0, 'yaw_after': 0.0},       # 시작 후 앞쪽 통로
            {'x': -8.0,  'y': -12.0, 'z': 4.0, 'yaw_after': 0.0},       # (-10,-10) 마커 근처
            {'x': 0.0,   'y': -4.0,  'z': 4.0, 'yaw_after': 0.0},       # 중앙 통로, (0,0) 마커 시야
            {'x': 10.0,  'y': 8.0,   'z': 4.0, 'yaw_after': 0.0},       # (10,10) 마커 근처
            {'x': 10.0,  'y': -6.0,  'z': 4.0, 'yaw_after': 0.0},       # 우측 아래 통로
            {'x': 0.0,   'y': 12.0,  'z': 4.0, 'yaw_after': 0.0},       # 상단 중앙 통로
            {'x': -10.0, 'y': 8.0,   'z': 4.0, 'yaw_after': 0.0},       # 좌측 상단 통로
            {'x': -8.0,  'y': -2.0,  'z': 4.0, 'yaw_after': 0.0},       # 좌측 중앙 통로
            {'x': 0.0,   'y': -18.0, 'z': 4.0, 'yaw_after': 0.0}        # 루프 귀환
        ]

        # 0번 지점 (시작 지점) — 이륙 고도도 4.0m로
        self.takeoff_target = {'x': 2.0, 'y': -26, 'z': 4.0}

        self.waypoint_index = 0
        self.state = 'TAKE_OFF' # TAKE_OFF, MOVE, ALIGN_EXTRA
        self.current_extra_yaw = 0.0 

        # 첫 순회(1번~9번) 이후에는 1번 웨이포인트를 건너뛰기 위한 플래그
        self.first_loop_done = False

        # 추가 회전 시작 시점의 기준 yaw (ALIGN_EXTRA에서만 사용)
        self.extra_yaw_start = None

        # 6. 드론 포즈 구독 
        # 드론의 현재 위치와 방향 정볼르 실시간으로 받아옴
        self.current_pose = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0} 

        # ★ odometry 토픽 구독 (ROS 쪽 이름과 타입 맞추기)
        self.create_subscription(
            Odometry,
            '/model/X4/odometry',
            self.pose_callback,
            10
        )
        # Odometry : 위치 + 방향 + 선속도/각속도 등 포함 (여기서는 pose만 사용)

        self.patrol_timer = self.create_timer(0.1, self.patrol_loop)        
        self.is_patrolling = True
        self.target_item_name = None
        self.target_marker_id = 999 # 가정: 찾아야 할 마커 ID
        self.last_marker_id = None

    # =========================================================================================
    # 헬퍼 함수
    # =========================================================================================
    
    def get_distance(self):
        """다음 웨이포인트까지의 2D 거리 계산"""
        target = self.waypoints[self.waypoint_index]
        dx = target['x'] - self.current_pose['x']
        dy = target['y'] - self.current_pose['y']
        return math.sqrt(dx**2 + dy**2)

    def pose_callback(self, msg: Odometry):
        """현재 드론의 포즈 (위치 및 Yaw 각도) 업데이트"""
        # msg: nav_msgs/Odometry
        pose = msg.pose.pose

        self.current_pose['x'] = pose.position.x
        self.current_pose['y'] = pose.position.y
        self.current_pose['z'] = pose.position.z

        q = pose.orientation
        roll, pitch, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.current_pose['yaw'] = yaw

    def aruco_callback(self, msg: ArucoMarkers):
        """ArucoMarkers 메시지에서 목표 마커 위치를 저장하고 퍼블리시"""
        if not msg.marker_ids:
            return

        # target_marker_id가 999면 아무 ID나 첫 번째로 저장
        target_id = None
        target_pose = None
        if self.target_marker_id == 999:
            target_id = msg.marker_ids[0]
            target_pose = msg.poses[0]
        else:
            for mid, pose in zip(msg.marker_ids, msg.poses):
                if mid == self.target_marker_id:
                    target_id = mid
                    target_pose = pose
                    break

        if target_pose is None:
            return

        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = target_pose

        self.last_marker_id = target_id
        self.last_marker_pose = ps
        self.last_marker_pub.publish(ps)
        self.get_logger().info(
            f"ArUco marker detected (ID={target_id}) at "
            f"x={ps.pose.position.x:.2f}, y={ps.pose.position.y:.2f}, z={ps.pose.position.z:.2f}"
        )
        # CSV에 기록
        try:
            with self.csv_path.open('a', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([
                    target_id,
                    ps.pose.position.x,
                    ps.pose.position.y,
                    ps.pose.position.z,
                    ps.header.stamp.sec,
                    ps.header.stamp.nanosec
                ])
        except Exception as e:
            self.get_logger().warn(f"Failed to write CSV: {e}")

    # =========================================================================================
    # 메인 루프 (순회 제어)
    # =========================================================================================
    
    def patrol_loop(self):
        """웨이포인트 순회 및 지정된 지점에서 추가 회전 실행"""
        cmd = Twist() # 초기값 0
        
        if not self.is_patrolling:
            self.vel_pub.publish(cmd) # 호버링
            return

        # 목표 웨이포인트
        target_wp = self.waypoints[self.waypoint_index]
        target_dist = self.get_distance() # 현재 위치와 목표 웨이포인트까지의 직선거리
        
        # 이륙 및 목표 고도(3.0m) 도달 확인
        if self.state == 'TAKE_OFF': # 이륙 단계
            if abs(self.current_pose['z'] - self.takeoff_target['z']) > 0.1:
                cmd.linear.z = 0.5 if self.current_pose['z'] < self.takeoff_target['z'] else -0.5
                # 목표 고도와 현재 고도 간의 오차가 0.1미터 이하가 될 때까지 설정된 속도로 수직 이동하여 수준을 맞춤
            else:
                self.state = 'MOVE' # MOVE로 전환
                self.get_logger().info(
                    f"Taken Off. Moving to WP {self.waypoint_index + 1} (Index {self.waypoint_index})."
                )
                
        # 목표 지점까지 이동 (Yaw를 고정한 채로 옆/앞/뒤로 이동)
        elif self.state == 'MOVE':
            cmd.linear.z = 0.0 # Z축 고도 유지 (호버링)
            
            if target_dist > 0.5: # 0.5m 이상 남았으면 이동 명령 계산
                
                # 1. 월드 좌표계에서의 목표 방향 벡터 (속도 V=1.0m/s로 고정)
                target_x = target_wp['x']
                target_y = target_wp['y']
                current_x = self.current_pose['x']
                current_y = self.current_pose['y']
                current_yaw = self.current_pose['yaw']
                
                # 목표 지점까지의 단위 벡터 (월드 프레임)
                if target_dist > 0.01:
                    # 목표 속도 1.0 m/s
                    vx_world = (target_x - current_x) / target_dist * 1.0 
                    vy_world = (target_y - current_y) / target_dist * 1.0
                else:
                    vx_world, vy_world = 0.0, 0.0

                # 2. 월드 좌표계 속도를 드론 바디 좌표계 속도(cmd.linear.x, cmd.linear.y)로 변환
                # R(-yaw) 행렬 적용
                cmd.linear.x = vx_world * math.cos(current_yaw) + vy_world * math.sin(current_yaw)
                cmd.linear.y = -vx_world * math.sin(current_yaw) + vy_world * math.cos(current_yaw)
                
            else: 
                # 도착: 추가 Yaw 회전값을 읽고 상태 전이
                self.current_extra_yaw = target_wp['yaw_after']
                
                if abs(self.current_extra_yaw) > 0.01:
                    # 추가 Yaw 회전이 필요한 경우
                    self.state = 'ALIGN_EXTRA'
                    self.extra_yaw_start = self.current_pose['yaw']  # ★ 기준 yaw 저장
                    self.get_logger().info(
                        f"Reached WP {self.waypoint_index + 1}. Starting extra rotation."
                    )
                else:
                    # 추가 Yaw 회전이 필요 없는 경우, 다음 웨이포인트로 바로 이동
                    self.goto_next_waypoint()

        # 추가 Yaw 회전 실행 (2번, 4번, 8번 지점에서 실행됨)
        elif self.state == 'ALIGN_EXTRA':
            # 기준 yaw가 비어 있으면 현재 yaw를 기준으로 한 번만 세팅 (안전장치)
            if self.extra_yaw_start is None:
                self.extra_yaw_start = self.current_pose['yaw']

            # 회전할 목표 Yaw 각도 계산: (시작할 때 yaw) + (추가 yaw)
            target_yaw = self.extra_yaw_start + self.current_extra_yaw
            target_yaw = math.atan2(math.sin(target_yaw), math.cos(target_yaw)) 
            # 360도를 넘어가더라도 ROS2의 표준 각도 범위 내에서 올바르게 표기 [-pi, pi]
            
            angle_diff = target_yaw - self.current_pose['yaw']
            angle_diff = math.atan2(math.sin(angle_diff), math.cos(angle_diff))
            
            if abs(angle_diff) > 0.1:
                cmd.angular.z = 0.5 if angle_diff > 0 else -0.5
            else:
                self.get_logger().info("Extra rotation complete. Moving to next WP.")
                self.extra_yaw_start = None   # 기준 yaw 초기화
                self.goto_next_waypoint()

        self.vel_pub.publish(cmd)

    def goto_next_waypoint(self):
        """다음 웨이포인트로 인덱스를 업데이트하고 상태를 초기화"""

        # 현재가 마지막 웨이포인트(9번, index 8)이면
        # 첫 번째 전체 순회를 끝냈다고 표시
        if self.waypoint_index == len(self.waypoints) - 1 and not self.first_loop_done:
            self.first_loop_done = True

        # 일단 기본적으로는 다음 인덱스로 이동 (0~8 순환)
        self.waypoint_index = (self.waypoint_index + 1) % len(self.waypoints)

        # 첫 순회가 끝난 이후에는 0번 인덱스(WP1)를 건너뛴다
        if self.first_loop_done and self.waypoint_index == 0:
            self.waypoint_index = 1

        self.state = 'MOVE'
        self.get_logger().info(
            f"Next target: WP {self.waypoint_index + 1} (Index {self.waypoint_index})."
        )

    '''
    def handle_find_item_request(self, request, response):
        """외부로부터 특정 물건 찾기 요청을 처리"""
        self.target_item_name = request.item_to_find
        self.get_logger().info(f"Mission received: Find item '{self.target_item_name}'")
        
        # (item_db_interface를 통해 target_item_name에 해당하는 target_marker_id를 조회하는 로직 필요)
        
        response.found = False
        response.message = f"Starting patrol to find {self.target_item_name}..."
        self.is_patrolling = True
        return response

    def detection_callback(self, msg):
        """Aruco 마커 인식 결과를 처리"""
        if not self.is_patrolling or self.target_item_name is None:
            return
        
        # ArucoDetection 메시지에서 ID 확인
        if msg.marker_id == self.target_marker_id:
            self.get_logger().info(f"Target item ({self.target_item_name}) found at Marker ID {msg.marker_id}!")
            
            # 1. 순회 중지 및 호버링
            self.is_patrolling = False
            
            # 2. 운반 로봇에게 임무 전달 (Action Client를 사용)
            self.send_transport_goal(msg.world_x, msg.world_y, self.target_item_name)
            
            # (임무 전달 후, 일정 시간 대기 후 다시 순회를 시작하는 로직 추가 가능)

    def send_transport_goal(self, x, y, item):
        """운반 로봇에게 픽업 명령을 내리는 함수"""
        self.get_logger().info(f"Sending transport goal for {item} to X:{x:.2f}, Y:{y:.2f}")
        
        # ACTION CLIENT 로직: TransportItem.action을 사용하여 목표를 전송
        # goal_msg = TransportItem.Goal(target_x=x, target_y=y, item_name=item)
        # self.transport_action_client.wait_for_server()
        # self.transport_action_client.send_goal_async(goal_msg)
    '''

def main(args=None):
    rclpy.init(args=args)
    node = DronePatrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
