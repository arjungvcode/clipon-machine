"""Run from the server folder:  python3 -m unittest -v"""
import unittest

import oee


def row(ts, active=0, idle=0, off=0, fault=0, **kw):
    return {"ts": ts, "active_s": active, "idle_s": idle, "off_s": off, "fault_s": fault,
            "detached_s": 0, "active_wh": kw.get("awh", 0), "idle_wh": kw.get("iwh", 0),
            "abandoned_s": kw.get("ab", 0)}


class OeeMath(unittest.TestCase):
    def test_categories(self):
        self.assertEqual([oee.stop_category(s) for s in (30, 119, 120, 900, 901, 4000)],
                         ["Micro", "Micro", "Minor", "Minor", "Major", "Major"])

    def test_oee_figures(self):
        # 8 h planned, 6 h running, 600 parts at a 30 s target: A 75%, P 83.3%
        f = oee.oee_figures(8 * 3600, 6 * 3600, 600, 30)
        self.assertAlmostEqual(f["availability"], 0.75)
        self.assertAlmostEqual(f["performance"], 600 * 30 / (6 * 3600))
        self.assertAlmostEqual(f["oee"], 0.75 * 600 * 30 / (6 * 3600))
        self.assertIsNone(f["quality"])
        self.assertIn("quality not measured", f["basis"])
        # faster than target is capped at 100%
        self.assertEqual(oee.oee_figures(3600, 3600, 1000, 30)["performance"], 1.0)
        # no target or no parts: availability only, and it says so
        g = oee.oee_figures(3600, 1800, 0, 30)
        self.assertEqual((g["performance"], g["oee"], g["basis"]), (None, 0.5, "availability only"))
        self.assertEqual(oee.oee_figures(3600, 1800, 40, 0)["performance"], None)
        # nothing observed: no number, not a zero
        self.assertIsNone(oee.oee_figures(0, 0, 0, 30)["oee"])
        # quality when good parts are known
        q = oee.oee_figures(3600, 3600, 100, 36, good_parts=90)
        self.assertAlmostEqual(q["oee"], 1.0 * 1.0 * 0.9)

    def test_avg_cycle(self):
        self.assertEqual(oee.avg_cycle_s(300, 10), 30)
        self.assertIsNone(oee.avg_cycle_s(300, 0))


class Stops(unittest.TestCase):
    def test_micro_minor_major_from_readings(self):
        rows = []
        t = 1000.0
        def add(**k):
            nonlocal t
            t += 30
            rows.append(row(t, **k))
        for _ in range(4): add(active=30)
        add(active=10, idle=20)                      # a 20 s stop ended inside the reading: micro
        for _ in range(4): add(active=30)
        for _ in range(4): add(idle=30)              # 2 min idle
        add(active=30)
        for _ in range(40): add(idle=30)             # 20 min idle: major
        add(active=30)
        stops = oee.find_stops(rows)
        self.assertEqual([s["category"] for s in stops], ["Micro", "Minor", "Major"])
        self.assertEqual([round(s["seconds"]) for s in stops], [20, 120, 1200])
        self.assertTrue(all(not s["open"] for s in stops))
        summary = oee.stop_summary(stops)
        self.assertEqual({k: v["count"] for k, v in summary.items()}, {"Micro": 1, "Minor": 1, "Major": 1})

    def test_open_stop_gap_and_off_time(self):
        rows = [row(1030, idle=30), row(1060, idle=30), row(1090, off=30)]
        stops = oee.find_stops(rows)
        self.assertEqual(len(stops), 1)
        self.assertTrue(stops[0]["open"])
        self.assertAlmostEqual(stops[0]["seconds"], 90)    # machine off in paid time counts
        gappy = [row(1030, idle=30), row(1060, idle=30), row(5000, idle=30), row(5030, idle=30)]
        self.assertEqual([round(s["seconds"]) for s in oee.find_stops(gappy)], [60, 60])
        self.assertEqual(oee.find_stops([row(1030, active=25, idle=5)]), [])   # 5 s: a part swap


class Energy(unittest.TestCase):
    def test_cost_split_and_peak(self):
        rows = [row(1, active=30, idle=0, awh=60),      # 7.2 kW
                row(2, active=0, idle=30, iwh=10, ab=30),   # 1.2 kW, nobody there
                row(3, active=10, idle=20, awh=20, iwh=5)]
        e = oee.energy_figures(rows, tariff=9.0)
        self.assertAlmostEqual(e["kwh_active"], 0.08)
        self.assertAlmostEqual(e["kwh_idle"], 0.015)
        self.assertAlmostEqual(e["cost_total"], 0.095 * 9)
        self.assertAlmostEqual(e["cost_idle"], 0.015 * 9)
        self.assertAlmostEqual(e["idle_share"], 0.015 / 0.095)
        self.assertAlmostEqual(e["kwh_unattended"], 0.010)
        self.assertAlmostEqual(e["peak_kw"], 7.2)

    def test_kw_of(self):
        self.assertAlmostEqual(oee.kw_of(60, 0, 30, 0), 7.2)
        self.assertIsNone(oee.kw_of(0, 0, 0, 0))


class Ladder(unittest.TestCase):
    def test_levels(self):
        ladder = oee.DEFAULT_LADDER
        self.assertEqual([oee.ladder_level(ladder, m * 60) for m in (1, 5, 14, 15, 29, 30, 90)],
                         [0, 1, 1, 2, 2, 3, 3])


if __name__ == "__main__":
    unittest.main()
