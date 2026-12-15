from pathlib import Path
c = Path("ik_chess/real/config.py"); s = c.read_text()
anchor = "    planner_margin_deg: float = 0.11"
assert anchor in s and "pan_backlash_deg" not in s
s = s.replace(anchor, "    pan_backlash_deg: float = 0.0          # swivel play, each way (deg): >0 = the arm trails the servo by this much in the last direction of motion;\n"
                      "                                           # the driver then leads the servo by it (2026-12-05: 80 hand touches on the 42 mm board fit 0.67-0.74)\n" + anchor, 1)
c.write_text(s)
d = Path("ik_chess/real/driver.py"); s = d.read_text()
old_init = "        self.connected = False\n\n    def _apply_gains(self, limp):"
assert old_init in s
s = s.replace(old_init, "        self.connected = False\n"
              "        self.pan_b = float(np.radians(getattr(cfg, \"pan_backlash_deg\", 0.0) or 0.0))   # swivel backlash compensation (0 = off)\n"
              "        self._pan_dir, self._pan_ref = 0, None\n\n    def _apply_gains(self, limp):", 1)
old_rw = """    def read_q(self):
        return self.units.from_lerobot(self._present())

    def send_q(self, q6):
        self.robot.send_action(self.units.to_lerobot(q6))
"""
new_rw = """    def read_q(self):
        q = self.units.from_lerobot(self._present())
        if self.pan_b and self._pan_dir:              # the arm trails the servo by the play in the last direction of motion
            q = np.array(q, float); q[0] -= self._pan_dir * self.pan_b
        return q

    def send_q(self, q6):
        if self.pan_b:                                # backlash compensation of the swivel: lead the servo by the play
            q6 = np.array(q6, float); x = float(q6[0]); eps = np.radians(0.1)
            if self._pan_ref is None:
                self._pan_ref = x
            elif (self._pan_dir >= 0 and x > self._pan_ref) or (self._pan_dir <= 0 and x < self._pan_ref):
                self._pan_ref = x if self._pan_dir else self._pan_ref
            if x > self._pan_ref + eps and self._pan_dir <= 0:
                self._pan_dir, self._pan_ref = 1, x
            elif x < self._pan_ref - eps and self._pan_dir >= 0:
                self._pan_dir, self._pan_ref = -1, x
            elif self._pan_dir > 0 and x > self._pan_ref or self._pan_dir < 0 and x < self._pan_ref:
                self._pan_ref = x
            q6[0] = x + self._pan_dir * self.pan_b
        self.robot.send_action(self.units.to_lerobot(q6))
"""
assert old_rw in s
s = s.replace(old_rw, new_rw, 1)
if "import numpy as np" not in s:
    s = s.replace('"""\n', '"""\nimport numpy as np\n', 1)
d.write_text(s); print("patched")
