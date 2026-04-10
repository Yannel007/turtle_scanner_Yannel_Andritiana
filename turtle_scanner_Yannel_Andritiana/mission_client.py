import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from turtle_interfaces.srv import ResetMission


class MissionClient(Node):
    def __init__(self):
        super().__init__('mission_client')

        self.cycles_total = 3
        self.cycles_done = 0
        self.waiting_for_detection = True   # Attendre True sur /target_detected
        self.call_in_progress = False

        self.reset_client = self.create_client(ResetMission, '/reset_mission')

        self.sub_detected = self.create_subscription(
            Bool, '/target_detected', self.cb_detected, 10)

        self.get_logger().info(
            f'MissionClient démarré. {self.cycles_total} cycles à effectuer.')

    def cb_detected(self, msg: Bool):
        if not msg.data:
            return                          # Cible pas encore trouvée
        if not self.waiting_for_detection:
            return                          # On attend un prochain cycle
        if self.call_in_progress:
            return

        if self.cycles_done >= self.cycles_total:
            self.get_logger().info('Tous les cycles terminés. Mission accomplie !')
            return

        self.call_in_progress = True
        self.waiting_for_detection = False
        self.send_reset()

    def send_reset(self):
        if not self.reset_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error('Service /reset_mission indisponible.')
            self.call_in_progress = False
            return

        request = ResetMission.Request()
        request.random_target = True

        future = self.reset_client.call_async(request)
        future.add_done_callback(self.cb_reset_done)

    def cb_reset_done(self, future):
        self.cycles_done += 1
        try:
            result = future.result()
            self.get_logger().info(
                f'[Cycle {self.cycles_done}/{self.cycles_total}] '
                f'Réponse : {result.message}'
            )
        except Exception as e:
            self.get_logger().error(f'Erreur reset : {e}')

        self.call_in_progress = False

        if self.cycles_done < self.cycles_total:
            self.waiting_for_detection = True   # Prêt pour le prochain cycle
        else:
            self.get_logger().info(
                f'Tous les {self.cycles_total} cycles complétés. Arrêt du client.')


def main(args=None):
    rclpy.init(args=args)
    node = MissionClient()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
