#!/usr/bin/python3
"""Commande le moteur du RPLidar A1 via MOTOCTL (GPIO18 par defaut).

Le moteur tourne tant que le noeud vit. Service ~/set_motor (std_srvs/SetBool)
pour l'arreter ou le relancer, parametre `duty` (0 a 100 %) pour la vitesse.
"""
import signal

import lgpio
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import SetBool

PWM_FREQ_HZ = 1000  # PWM logicielle lgpio


def open_header_gpiochip():
    """Ouvre le gpiochip du connecteur 40 broches (RP1 sur Pi 5)."""
    for n in range(8):
        try:
            handle = lgpio.gpiochip_open(n)
        except lgpio.error:
            continue
        if lgpio.gpio_get_chip_info(handle)[3] == 'pinctrl-rp1':
            return handle
        lgpio.gpiochip_close(handle)
    raise RuntimeError('gpiochip pinctrl-rp1 introuvable')


class LidarMotor(Node):

    def __init__(self):
        super().__init__('lidar_motor')
        self.pin = self.declare_parameter('pin', 18).value
        self.duty = float(self.declare_parameter('duty', 100.0).value)
        if not 0.0 <= self.duty <= 100.0:
            raise ValueError('duty doit etre entre 0 et 100')
        self.enabled = True
        self.pwm_active = False
        self.chip = open_header_gpiochip()
        lgpio.gpio_claim_output(self.chip, self.pin, 0)
        self.apply()
        self.add_on_set_parameters_callback(self.on_parameters)
        self.create_service(SetBool, '~/set_motor', self.on_set_motor)

    def apply(self):
        duty = self.duty if self.enabled else 0.0
        if 0.0 < duty < 100.0:
            lgpio.tx_pwm(self.chip, self.pin, PWM_FREQ_HZ, duty)
            self.pwm_active = True
        else:
            if self.pwm_active:
                # lgpio refuse cet appel si aucune PWM ne tourne
                lgpio.tx_pwm(self.chip, self.pin, 0, 0)
                self.pwm_active = False
            lgpio.gpio_write(self.chip, self.pin, int(duty >= 100.0))
        if rclpy.ok():
            self.get_logger().info(f'MOTOCTL a {duty:.0f} %')

    def on_parameters(self, params):
        for param in params:
            if param.name == 'pin':
                return SetParametersResult(successful=False, reason='pin non modifiable')
            if param.name == 'duty':
                if not 0.0 <= param.value <= 100.0:
                    return SetParametersResult(successful=False, reason='duty hors 0-100')
                self.duty = float(param.value)
                self.apply()
        return SetParametersResult(successful=True)

    def on_set_motor(self, request, response):
        self.enabled = request.data
        self.apply()
        response.success = True
        response.message = 'moteur en marche' if self.enabled else 'moteur arrete'
        return response

    def stop(self):
        self.enabled = False
        self.apply()
        lgpio.gpiochip_close(self.chip)


def main():
    rclpy.init()
    node = LidarMotor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # ros2 launch peut envoyer un second SIGINT pendant le nettoyage
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
