# SPDX-License-Identifier: BSD-2-Clause-Patent
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from sleep_history import summarize


def capture(rows, first=0, lost=0):
    end = first + len(rows)
    lines = [f"[slph] begin v=1 first={first} next={end} lost={lost} now_ms=99000000"]
    for i, (at, detail) in enumerate(rows, first):
        lines.append(f"[slph] id={i} ms={at} event={detail}")
    lines.append(f"[slph] end next={end} complete=1")
    return "\r\n".join(lines)


OFF = "off soc=80 age_ms=400 external=0 depth=0 panel=1"
PLAN = "plan soc=80 age_ms=200 external=0 depth=3 panel=-1"
ON = "on soc=76 age_ms=2100 external=0 depth=0 panel=1"
WAKE = ("wake slept_ms=100000 aosd_ms=99000 ddr_ms=99500 cut=0 waits=10 refused=0 varied=1 "
        "n=10 changes=7 uv=4000000 steps100=5000 rc=0 plug=0 why=power key")
NIGHT = [(0, OFF), (10000, PLAN), (111000, WAKE), (115000, PLAN),
         (217000, WAKE.replace("power key", "timer")), (220000, ON)]


class HistoryTests(unittest.TestCase):
    def test_two_cycles(self):
        result = summarize(capture(NIGHT))["intervals"][0]
        self.assertEqual(result["off_ms"], 220000)
        self.assertEqual(result["first_plan_ms"], 10000)
        self.assertEqual(result["sleep_ms"], 200000)
        self.assertEqual(result["outside_sleep_ms"], 20000)
        self.assertEqual(result["aosd_ms"], 198000)
        self.assertEqual(result["ddr_ms"], 199000)
        self.assertEqual(result["wake_reasons"], {"power key": 1, "timer": 1})
        self.assertEqual(result["sleep_gauge_mw"], 196.0)
        self.assertEqual(result["off_soc_cached"], 80)
        self.assertEqual(result["on_soc_cached"], 76)

    def test_screen_is_not_platform_sleep(self):
        text = capture(NIGHT)
        result = summarize(text)["intervals"][0]
        self.assertTrue(result["panel_off_ok"] and result["panel_on_ok"])
        self.assertEqual(result["requested_depths"], {"SS3": 2})
        self.assertEqual(result["psci_waits"], 20)
        self.assertEqual(result["cut_reasons"], {})
        result = summarize(text.replace("panel=1", "panel=0", 1)
                           .replace("depth=3", "depth=1", 1)
                           .replace("cut=0 waits=10 refused=0", "cut=2 waits=0 refused=4", 1))["intervals"][0]
        self.assertFalse(result["panel_off_ok"])
        self.assertTrue(result["panel_on_ok"])
        self.assertEqual(result["requested_depths"], {"C4": 1, "SS3": 1})
        self.assertEqual(result["psci_waits"], 10)
        self.assertEqual(result["deep_refusals"], 4)
        self.assertEqual(result["cut_reasons"], {"display_restless": 1})
        for old, new in (("depth=3", "depth=4"), ("panel=-1", "panel=0"),
                         ("panel=1", "panel=-1"), ("cut=0", "cut=4")):
            with self.subTest(new=new), self.assertRaises(ValueError):
                summarize(text.replace(old, new, 1))

    def test_incomplete_or_replayed(self):
        text = capture(NIGHT)
        for bad in ("", text.split("end next")[0], text.replace("complete=1", "complete=0"),
                    text.replace("id=2", "id=1"), text.replace("ms=111000", "ms=9999"),
                    text.replace("v=1", "v=2"), text.replace("id=3", "id=88"),
                    text.replace("slept_ms=100000", "slept_ms=120000"),
                    text.replace("lost=0", "lost=1"), text + "\n[slph] busy"):
            with self.subTest(bad=bad[:50]), self.assertRaises(ValueError):
                summarize(bad)
        self.assertEqual(len(summarize(text + "\n" + text)["intervals"]), 1)

    def test_queue_busy_and_wire_width(self):
        text = capture(NIGHT)
        for reply in ("[slp] busy", "[slph] busy", "[slph] begin v=1"):
            with self.subTest(reply=reply), self.assertRaises(ValueError):
                summarize(text + "\r\n" + reply + "\r\n")
        # A later valid response supersedes the busy reply.
        self.assertEqual(len(summarize("[slp] busy\n" + text)["intervals"]), 1)
        for old, new in (("now_ms=99000000", f"now_ms={1 << 64}"),
                         ("changes=7", f"changes={1 << 32}"),
                         ("age_ms=2100", f"age_ms={1 << 32}"),
                         ("rc=0", f"rc={1 << 31}"),
                         ("plug=0", "plug=-2147483649"),
                         ("soc=80", "soc=2147483648"),
                         ("aosd_ms=99000", f"aosd_ms={1 << 63}")):
            with self.subTest(field=old), self.assertRaises(ValueError):
                summarize(text.replace(old, new, 1))
        huge = 10**350
        rows = [(0, OFF), (1, PLAN),
                (huge+3, WAKE.replace("100000", str(huge))), (huge+10, ON)]
        with self.assertRaises(ValueError):
            summarize(capture(rows).replace("now_ms=99000000", f"now_ms={huge+100}"))
        with self.assertRaises(ValueError):
            summarize(capture(NIGHT, first=1 << 64))

    def test_partial_markers_and_open_validation(self):
        text = capture(NIGHT)
        for truncated in ("[slph]", "[slph] ", "[slph] b", "[slph] beg", "[slph] end",
                          "[slph]id=0", "[slph]x"):
            with self.subTest(suffix=truncated), self.assertRaises(ValueError):
                summarize(text + "\r\n" + truncated)
        for why in ("charg", "chargerr", "time", "power", "unknown"):
            with self.subTest(why=why), self.assertRaises(ValueError):
                summarize(text.replace("power key", why))
        for rows in ([(1, OFF), (2, WAKE)], [(1, OFF), (2, "cancel")],
                     [(1, OFF), (2, "gap")], [(1, OFF), (3, PLAN), (4, PLAN)],
                     [(1, OFF), (3, PLAN), (4, WAKE)]):
            with self.subTest(last=rows[-1]), self.assertRaises(ValueError):
                summarize(capture(rows))
        for rows in ([(0, OFF)], NIGHT[:2], NIGHT[:3], NIGHT[:4], NIGHT[:5]):
            self.assertEqual(summarize(capture(rows)), {"wrapped": False, "open": True, "intervals": []})
        for reason in ("timer", "interrupt storm", "nothing", "clock alarm", "cover",
                       "touch controller", "itself, to try again", "key read errors", "charger"):
            self.assertEqual(summarize(text.replace("power key", reason))["intervals"][0]
                             ["wake_reasons"][reason], 2 if reason == "timer" else 1)

    def test_unmatched_panel_on(self):
        for first, rows in [(0, [(1, ON)]), (0, [(1, OFF), (2, ON), (3, ON)]),
                            (80, [(1, ON), (2, ON)]), (80, [(1, OFF), (2, ON), (3, ON)])]:
            with self.subTest(first=first, rows=rows), self.assertRaises(ValueError):
                summarize(capture(rows, first=first))
        for first in (1, 80):
            result = summarize(capture([(1, ON), (2, OFF), (3, ON)], first=first))
            self.assertTrue(result["wrapped"])
            self.assertEqual(result["intervals"][0]["off_ms"], 1)

    def test_avoid_false_precision(self):
        for old, new in (("changes=7", "changes=1"), ("n=10", "n=0"), ("rc=0", "rc=-1"),
                         ("steps100=5000", "steps100=-111"), ("uv=4000000", "uv=0"),
                         ("plug=0", "plug=1"), ("external=0", "external=1"),
                         ("power key", "charger"), ("varied=1", "varied=0"), ("plug=0", "plug=-1")):
            result = summarize(capture(NIGHT).replace(old, new, 1))["intervals"][0]
            self.assertIsNone(result["sleep_gauge_mw"])
        result = summarize(capture(NIGHT).replace("age_ms=2100", "age_ms=999999")
                           .replace("aosd_ms=99000", "aosd_ms=-1", 1))["intervals"][0]
        self.assertIsNone(result["on_soc_cached"])
        self.assertIsNone(result["aosd_ms"])
        self.assertEqual(result["ddr_ms"], 199000)

    def test_plan_power_conflict(self):
        for flag in ("1", "-1"):
            plan = PLAN.replace("external=0", "external=" + flag)
            result = summarize(capture(NIGHT).replace(PLAN, plan, 1))["intervals"][0]
            self.assertIsNone(result["sleep_gauge_mw"])
            self.assertGreater(result["sleep_ms"], 0)

    def test_no_sleep_cancel_and_gap(self):
        result = summarize(capture([(0, OFF), (20000, PLAN), (25000, "cancel"), (55000, ON)]))["intervals"][0]
        self.assertEqual(result["cancelled"], 1)
        self.assertEqual(result["outside_sleep_ms"], 55000)
        self.assertIsNone(result["sleep_gauge_mw"])
        result = summarize(capture([(1, OFF), (100, ON)]))["intervals"][0]
        self.assertIsNone(result["first_plan_ms"])
        self.assertEqual(result["sleep_ms"], 0)
        for rows in ([(0, OFF), (1, "gap"), (2, ON)], [(0, OFF), (15, WAKE), (20, ON)],
                     [(0, OFF), (10, PLAN), (15, ON)], [(0, OFF), (1, OFF), (5, ON)]):
            with self.assertRaises(ValueError):
                summarize(capture(rows))

    def test_submillisecond_wake(self):
        # One successful platform entry can finish within the same counter millisecond.
        wake = WAKE.replace("slept_ms=100000", "slept_ms=0").replace("aosd_ms=99000", "aosd_ms=-1")
        wake = wake.replace("ddr_ms=99500", "ddr_ms=-1")
        trace = [(0, OFF), (5, PLAN), (5, wake), (7, ON), (8, OFF), (10, ON)]
        spans = summarize(capture(trace))["intervals"]
        self.assertEqual(len(spans), 2)
        self.assertEqual(spans[0]["wake_reasons"]["power key"], 1)
        self.assertEqual(spans[0]["sleep_ms"], 0)
        self.assertEqual(spans[0]["outside_sleep_ms"], 7)
        self.assertIsNone(spans[0]["sleep_gauge_mw"])
        self.assertIsNone(spans[0]["aosd_ms"])

    def test_crossing_panel_edges(self):
        # A root-domain plan can precede the delayed DCS confirmation.
        # Skip just that interval. Do not move power or time to its neighbors.
        for rows in ([(10, PLAN), (20, OFF), (100011, WAKE), (100012, ON)],
                     [(10, OFF), (11, PLAN), (100010, ON), (100012, WAKE)],
                     [(10, PLAN), (20, OFF), (21, "cancel"), (22, ON)]):
            log = [(1, OFF), (5, ON)] + rows + [(110000, OFF), (120000, ON)]
            report = summarize(capture(log))
            self.assertEqual([x["off_ms"] for x in report["intervals"]], [4, 10000])
            self.assertEqual(len(report["excluded"]), 1)
            self.assertEqual(report["excluded"][0]["reason"], "sleep_crossed_panel")
        clipped = [(10, OFF), (100011, WAKE), (100012, ON), (110000, OFF), (120000, ON)]
        report = summarize(capture(clipped,first=91))
        self.assertEqual(len(report["excluded"]), 1)
        self.assertEqual(report["intervals"][0]["off_ms"], 10000)
        # A plan that was cancelled before the panel changed is unrelated.
        self.assertEqual(len(summarize(capture([(1, PLAN), (2, "cancel"), (3, OFF),
                                                (4, ON)]))["intervals"]), 1)

    def test_gap_crossing_panels(self):
        # Missing outcomes must never look like a complete, awake-only interval.
        for part in ([(10, PLAN), (20, OFF), (30, ON), (40, "gap")],
                     [(10, OFF), (20, PLAN), (30, ON), (40, "gap")],
                     [(10, PLAN), (20, OFF), (30, "gap"), (40, ON)]):
            log = [(0, OFF), (5, ON)] + part + [(60, OFF), (90, ON)]
            report = summarize(capture(log))
            self.assertEqual([i["off_ms"] for i in report["intervals"]], [5, 30])
            self.assertEqual(len(report["excluded"]), 1)
            self.assertEqual(report["excluded"][0]["reason"], "sleep_crossed_panel")
        clipped = [(1, OFF), (2, ON), (3, "gap"), (4, OFF), (5, ON)]
        report = summarize(capture(clipped, first=50))
        self.assertEqual([i["off_at_ms"] for i in report["intervals"]], [4])
        self.assertEqual(len(report["excluded"]), 1)

    def test_cancel_followed_by_late_gap(self):
        # A cancellation can be logged before the CPU actually sleeps.
        # A second notification then reports the missed entry after ON.
        rows = [(1, OFF), (2, PLAN), (3, "cancel"), (10, ON), (11, "gap")]
        for first in (0, 4):
            with self.assertRaisesRegex(ValueError, "without a plan"):
                summarize(capture(rows, first=first))
        with self.assertRaisesRegex(ValueError, "without a plan"):
            summarize(capture(rows + [(12, OFF), (20, ON)]))

    def test_initially_dark(self):
        # A pre-registration OFF is outside the reliable range. Do not
        # fabricate its duration or discard later complete screen pairs.
        for prefix in ([(2, ON)], [(1, PLAN), (2, "cancel"), (3, ON)],
                       [(0, WAKE), (2, ON)]):
            result = summarize(capture(prefix + [(8, OFF), (15, ON)], first=1))
            self.assertTrue(result["wrapped"])
            self.assertEqual([i["off_ms"] for i in result["intervals"]], [7])

    def test_clipped_and_open(self):
        result = summarize(capture([(0, WAKE), (1, ON), (2, OFF), (10, ON), (20, OFF)], first=80))
        self.assertTrue(result["wrapped"])
        self.assertTrue(result["open"])
        self.assertEqual(len(result["intervals"]), 1)
        self.assertEqual(result["intervals"][0]["off_ms"], 8)
        self.assertEqual(summarize(capture([]))["intervals"], [])


if __name__ == "__main__":
    unittest.main()
