"""
fusion.py
Sensor fusion logic combining GPS and INS data.
Implements a complementary filter that uses GPS when available
and falls back to INS dead reckoning during GPS dropout periods.
This mirrors the core behavior of Embedded GPS/INS (EGI) systems
used in real avionics navigation subsystems.
"""


class EGIFusion:
    """
    Embedded GPS/INS (EGI) sensor fusion system.

    Fuses GPS position fixes with INS dead reckoning to maintain
    continuous position estimates even during GPS signal loss.

    Strategy:
        - When GPS is available: correct INS drift using GPS fix
        - When GPS is unavailable: rely on INS dead reckoning only
        - Track dropout periods to measure drift accumulation
    """

    def __init__(self, ins, gps):
        self.ins = ins
        self.gps = gps
        self.position_log = []
        self.gps_log = []
        self.dropout_log = []
        self.in_dropout = False

    def update(self, true_x, true_y, true_accel_x, true_accel_y,
               true_angular_rate, t):
        """
        Performs one fusion update step.

        Args:
            true_x, true_y: Ground truth position (for comparison)
            true_accel_x, true_accel_y: True accelerations
            true_angular_rate: True angular rate
            t: Current simulation time

        Returns:
            dict: State containing estimated position, GPS fix, and GPS status
        """
        # Step INS forward
        ins_x, ins_y = self.ins.step(true_accel_x, true_accel_y, true_angular_rate)

        # Attempt GPS fix
        gps_fix = self.gps.get_fix(true_x, true_y, t)
        gps_available = gps_fix is not None

        if gps_available:
            # Correct INS drift with GPS fix
            self.ins.correct(gps_fix[0], gps_fix[1])
            self.gps_log.append((t, gps_fix[0], gps_fix[1]))
            if self.in_dropout:
                self.in_dropout = False
        else:
            # GPS unavailable — pure INS dead reckoning
            if not self.in_dropout:
                self.in_dropout = True
                self.dropout_log.append(t)

        # Log estimated position
        self.position_log.append((t, self.ins.x, self.ins.y, true_x, true_y))

        return {
            'time': t,
            'est_x': self.ins.x,
            'est_y': self.ins.y,
            'true_x': true_x,
            'true_y': true_y,
            'gps_available': gps_available,
            'gps_fix': gps_fix,
        }