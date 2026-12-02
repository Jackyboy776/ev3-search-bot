"""
b_button.py - Behaviour 6: Button (priority 6, highest).

Trigger: the Left button on the EV3 brick is pressed.
Action:  stop, play a victory tune, terminate the program.

The tune is started with PLAY_NO_WAIT_FOR_COMPLETE and arbritrator.stop() is
called straight away; main() then waits two seconds before tearing the
threads down so that the tune is actually heard.
"""

from subsumption import Behavior


class ButtonStop(Behavior):

    PRIORITY = 6
    NAME = 'BUTTON'

    def take_control(self):
        return self.sensors.left_button()

    def action(self):
        self.robot.stop()
        self.screen.pin(['BUTTON', 'Victory!', 'Program ending'])
        self.speaker.victory()
        self.arbitrator.stop()
