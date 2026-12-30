"""Gate launch actions on successful completion of the TCP check."""

from launch.actions import Shutdown


def after_valid_tcp(*actions):
    def on_exit(event, context):
        if event.returncode != 0:
            return [Shutdown(reason="TCP validation did not complete successfully")]
        return list(actions)

    return on_exit
