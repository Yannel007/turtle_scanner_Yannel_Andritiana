import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from turtlesim.srv import Spawn, Kill
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from turtle_interfaces.srv import ResetMission
import math
import random


class TurtleScannerNode(Node):
    def __init__(self):
        super().__init__('turtle_scanner_node')

        # ── Attributs de pose ──────────────────────────────────────────────
        self.pose_scanner = None
        self.pose_target = None

        # ── Paramètres serpentin ───────────────────────────────────────────
        self.nb_lignes = 5
        self.y_start = 1.0
        self.y_step = 2.0
        self.x_min = 1.0
        self.x_max = 10.0
        self.linear_speed_max = 2.0
        self.Kp_ang = 6.0
        self.Kp_lin = 1.5
        self.waypoint_tolerance = 0.3
        self.detection_radius = 1.5

        # ── État de la mission ─────────────────────────────────────────────
        self.waypoints = []
        self.current_wp_index = 0
        self.scanning = False
        self.target_detected = False

        # ── Subscribers ────────────────────────────────────────────────────
        self.sub_scanner = self.create_subscription(
            Pose, '/turtle1/pose', self.cb_pose_scanner, 10)
        self.sub_target = self.create_subscription(
            Pose, '/turtle_target/pose', self.cb_pose_target, 10)

        # ── Publisher cmd_vel ──────────────────────────────────────────────
        self.pub_cmd = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)

        # ── Publisher /target_detected ─────────────────────────────────────
        self.pub_detected = self.create_publisher(Bool, '/target_detected', 10)

        # ── Clients de services ────────────────────────────────────────────
        self.spawn_client = self.create_client(Spawn, '/spawn')
        self.kill_client = self.create_client(Kill, '/kill')

        # ── Service /reset_mission ─────────────────────────────────────────
        self.reset_srv = self.create_service(
            ResetMission, '/reset_mission', self.cb_reset_mission)

        # ── Timer principal (20 Hz) ────────────────────────────────────────
        self.timer = self.create_timer(0.05, self.scan_step)

        # ── Génération initiale des waypoints ──────────────────────────────
        self.generate_waypoints()
        self.scanning = True
        self.get_logger().info('TurtleScannerNode démarré. Balayage en cours...')

    # ══════════════════════════════════════════════════════════════════════
    # Callbacks de pose
    # ══════════════════════════════════════════════════════════════════════
    def cb_pose_scanner(self, msg):
        self.pose_scanner = msg

    def cb_pose_target(self, msg):
        self.pose_target = msg

    # ══════════════════════════════════════════════════════════════════════
    # Génération des waypoints serpentin
    # ══════════════════════════════════════════════════════════════════════
    def generate_waypoints(self):
        self.waypoints = []
        for i in range(self.nb_lignes):
            y = self.y_start + i * self.y_step
            # Ligne paire → droite vers x_max, ligne impaire → retour vers x_min
            if i % 2 == 0:
                self.waypoints.append((self.x_max, y))
            else:
                self.waypoints.append((self.x_min, y))
        self.current_wp_index = 0
        self.get_logger().info(f'Waypoints générés : {self.waypoints}')

    # ══════════════════════════════════════════════════════════════════════
    # Calculs géométriques
    # ══════════════════════════════════════════════════════════════════════
    def compute_angle(self, ax, ay, bx, by):
        return math.atan2(by - ay, bx - ax)

    def compute_distance(self, ax, ay, bx, by):
        return math.sqrt((bx - ax) ** 2 + (by - ay) ** 2)

    # ══════════════════════════════════════════════════════════════════════
    # Boucle principale de scan (timer 20 Hz)
    # ══════════════════════════════════════════════════════════════════════
    def scan_step(self):
        # Attente que les poses soient disponibles
        if self.pose_scanner is None or self.pose_target is None:
            return

        # ── Détection de la cible ──────────────────────────────────────────
        dist_target = self.compute_distance(
            self.pose_scanner.x, self.pose_scanner.y,
            self.pose_target.x, self.pose_target.y
        )

        detected_msg = Bool()
        if dist_target < self.detection_radius and not self.target_detected:
            self.target_detected = True
            self.scanning = False
            self.stop_turtle()
            detected_msg.data = True
            self.pub_detected.publish(detected_msg)
            self.get_logger().info(
                f'Cible détectée à ({self.pose_target.x:.2f}, {self.pose_target.y:.2f}) !'
            )
            return
        else:
            detected_msg.data = self.target_detected
            self.pub_detected.publish(detected_msg)

        if not self.scanning:
            return

        # ── Fin du balayage ────────────────────────────────────────────────
        if self.current_wp_index >= len(self.waypoints):
            self.stop_turtle()
            self.scanning = False
            self.get_logger().info('Balayage terminé — cible non trouvée.')
            return

        # ── Navigation vers le waypoint courant ───────────────────────────
        wp_x, wp_y = self.waypoints[self.current_wp_index]
        dist = self.compute_distance(
            self.pose_scanner.x, self.pose_scanner.y, wp_x, wp_y)

        if dist < self.waypoint_tolerance:
            self.current_wp_index += 1
            return

        # Erreur angulaire normalisée
        theta_desired = self.compute_angle(
            self.pose_scanner.x, self.pose_scanner.y, wp_x, wp_y)
        e_ang = math.atan(math.tan((theta_desired - self.pose_scanner.theta) / 2))

        cmd = Twist()
        cmd.angular.z = self.Kp_ang * e_ang
        cmd.linear.x = min(self.Kp_lin * dist, self.linear_speed_max)
        self.pub_cmd.publish(cmd)

    def stop_turtle(self):
        cmd = Twist()
        self.pub_cmd.publish(cmd)

    # ══════════════════════════════════════════════════════════════════════
    # Service /reset_mission
    # ══════════════════════════════════════════════════════════════════════
    def cb_reset_mission(self, request, response):
        self.get_logger().info('Reset mission reçu...')
        self.stop_turtle()
        self.target_detected = False

        # Supprimer l'ancienne cible
        if self.kill_client.wait_for_service(timeout_sec=2.0):
            kill_req = Kill.Request()
            kill_req.name = 'turtle_target'
            self.kill_client.call_async(kill_req)

        # Spawner une nouvelle cible
        if not self.spawn_client.wait_for_service(timeout_sec=2.0):
            response.success = False
            response.message = 'Service /spawn indisponible.'
            return response

        spawn_req = Spawn.Request()
        if request.random_target:
            spawn_req.x = random.uniform(1.0, 10.0)
            spawn_req.y = random.uniform(1.0, 10.0)
        else:
            spawn_req.x = request.target_x
            spawn_req.y = request.target_y
        spawn_req.theta = random.uniform(0.0, 6.28)
        spawn_req.name = 'turtle_target'

        future = self.spawn_client.call_async(spawn_req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() is None:
            response.success = False
            response.message = 'Échec du respawn de la cible.'
            return response

        # Réinitialiser le balayage
        self.generate_waypoints()
        self.scanning = True

        response.success = True
        response.message = (
            f'Mission réinitialisée. Nouvelle cible à '
            f'({spawn_req.x:.2f}, {spawn_req.y:.2f}).'
        )
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = TurtleScannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
