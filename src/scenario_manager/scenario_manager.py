import argparse

from carla_connection import CarlaConnection
from config_loader import load_config
from static_vehicle_scenario import StaticVehicleScenario
from lead_vehicle_scenario import LeadVehicleScenario
from emergency_brake_scenario import EmergencyBrakeScenario


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="CARLA Scenario Manager"
    )

    parser.add_argument(
        "--config",
        required=True,
        help="Path to scenario YAML configuration",
    )

    return parser.parse_args()


def main():
    args = parse_arguments()

    config = load_config(args.config)

    carla_config = config["carla"]

    connection = CarlaConnection(
        host=carla_config.get(
            "host",
            "127.0.0.1",
        ),
        port=int(
            carla_config.get(
                "port",
                2000,
            )
        ),
        timeout=float(
            carla_config.get(
                "timeout",
                10.0,
            )
        ),
    )

    scenario = None

    try:
        world = connection.connect()

        print("CARLA CONNECTION: PASS")
        connection.print_status()

        scenario_name = config["scenario"]["name"]

        print()
        print("===== SCENARIO MANAGER =====")
        print("SCENARIO =", scenario_name)

        if scenario_name == "static_vehicle":

            scenario = StaticVehicleScenario(
                world,
                config,
            )

        elif scenario_name == "lead_vehicle":

            scenario = LeadVehicleScenario(
                connection.client,
                world,
                config,
            )

        elif scenario_name == "emergency_brake":

            scenario = EmergencyBrakeScenario(
                connection.client,
                world,
                config,
            )

        else:
            raise ValueError(
                f"Unsupported scenario: {scenario_name}"
            )

        scenario.run()

        print()
        print("SCENARIO RESULT: PASS")

    except KeyboardInterrupt:
        print()
        print("SCENARIO INTERRUPTED")

    except Exception as error:
        print()
        print("SCENARIO RESULT: FAIL")
        print(
            type(error).__name__,
            ":",
            error,
        )

        raise

    finally:
        if scenario is not None:
            scenario.cleanup()


if __name__ == "__main__":
    main()
