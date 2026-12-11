import rclpy

from cav_v2x.attack_injector import AttackInjector


def test_attack_params_come_from_the_params_file(tmp_path):
    """Regression: Humble's declare_parameters(namespace, ...) dropped YAML overrides, so
    attack_params in the config were silently replaced by the AttackParams defaults."""
    f = tmp_path / "p.yaml"
    f.write_text("attack_injector:\n  ros__parameters:\n    attack_params:\n"
                 "      speed_offset: -8.0\n      pos_offset: [1.0, 2.0]\n")
    rclpy.init(args=["--ros-args", "--params-file", str(f), "-p", "attack:=const_speed_offset"])
    try:
        n = AttackInjector()
        assert n._attack.p.speed_offset == -8.0
        assert n._attack.p.pos_offset == (1.0, 2.0)
        n.destroy_node()
    finally:
        rclpy.shutdown()
