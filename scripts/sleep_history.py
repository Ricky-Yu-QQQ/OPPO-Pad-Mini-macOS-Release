#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Summarize the latest 'slp history' response from a saved OPD2515 console log.

No device access. All times are counter milliseconds in this boot. The gauge
estimate covers sampled sleep only. It is not energy integrated over screen-off.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import re

WAKE_SOURCES = frozenset(("timer", "interrupt storm", "nothing", "power key", "clock alarm", "cover",
                          "charger", "touch controller", "itself, to try again", "key read errors"))
DEPTHS = ("WFI", "C4", "CL5", "SS3")
CUTS = ("as_planned", "wake_pending", "display_restless", "part_refused")
EDGE = re.compile(r"(off|on|plan) soc=(-?\d+) age_ms=(\d+) external=(-?\d+) depth=([0-3]) panel=(-1|0|1)")
WAKE = re.compile(r"wake slept_ms=(\d+) aosd_ms=(-?\d+) ddr_ms=(-?\d+) cut=([0-3]) waits=(\d+) refused=(\d+) varied=([01]) "
                  r"n=(\d+) changes=(\d+) uv=(\d+) steps100=(-?\d+) rc=(-?\d+) plug=(-?\d+) why=([a-z ,]+)")


def _number(raw, bits=64, signed=False):
    # Match the console wire type before arithmetic, including partial rings.
    if len(raw) > 20:
        raise ValueError("numeric field too long")
    value = int(raw)
    limit = 1 << (bits - int(signed))
    if not (-(limit if signed else 0) <= value < limit):
        raise ValueError("numeric field outside console type")
    return value


def _check_event(event):
    if event in ("cancel", "gap"):
        return
    edge = EDGE.fullmatch(event)
    if edge:
        _, pct, age, external, depth, panel = edge.groups()
        _number(pct, 32, True)
        _number(age, 32)
        if external not in ("-1", "0", "1"):
            raise ValueError("invalid cable state")
        if (edge[1] == "plan") != (panel == "-1") or (edge[1] != "plan" and depth != "0"):
            raise ValueError("invalid transition metadata")
        return
    wake = WAKE.fullmatch(event)
    if not wake or wake[14] not in WAKE_SOURCES:
        raise ValueError("invalid event or unknown wake source")
    _number(wake[1])
    for index in (2, 3):
        _number(wake[index], 64, True)
    for index in (5, 6, 8, 9, 10):
        _number(wake[index], 32)
    for index in (11, 12, 13):
        _number(wake[index], 32, True)


def _snapshot(text):
    # Keep even partial protocol markers, so a truncated new export cannot
    # silently select the last complete (but older) response.
    lines = []
    for raw in text.splitlines():
        line = raw.strip()
        if line.startswith("[slph") or line in ("[", "[s", "[sl", "[slp", "[slp] busy"):
            lines.append(line.removeprefix("[slph] "))
    # The USB console may replay an earlier response. Never fall back if the
    # newest dump is missing its trailer, contains a busy reply or lost events.
    start = next((i for i in reversed(range(len(lines))) if lines[i].startswith("begin ")), None)
    if start is None:
        raise ValueError("no slp history v1 response")
    header = re.fullmatch(r"begin v=1 first=(\d+) next=(\d+) lost=0 now_ms=(\d+)", lines[start])
    if not header:
        raise ValueError("unknown history version or lost events")
    first, end, now = map(_number, header.groups())
    rows = lines[start+1:-1]
    if (lines[-1] != f"end next={end} complete=1" or
            len(rows) != end-first or len(rows) > 64):
        raise ValueError("incomplete history or changed while being read")
    events = []
    last = 0
    for seq, row in enumerate(rows, first):
        match = re.fullmatch(r"id=(\d+) ms=(\d+) event=(.+)", row)
        if not match or _number(match[1]) != seq:
            raise ValueError("missing or reordered event")
        at, event = _number(match[2]), match[3]
        if at < last or at > now:
            raise ValueError("counter discontinuity")
        _check_event(event)
        last = at
        events.append((at, event))
    return first > 0, events


def _interval(rows):
    start, stop = rows[0][0], rows[-1][0]
    first_plan = plan = None
    sleep = aosd = ddr = cancelled = cut_count = refused_count = 0
    uncertain_power = False
    energy_proxy = 0.0
    gauge_ms = 0
    reasons, depths, cuts = Counter(), Counter(), Counter()
    panels = {}
    waits = 0
    soc = {}
    for at, event in rows:
        edge = EDGE.fullmatch(event)
        if edge:
            name, pct, age, external, depth, panel = edge.groups()
            uncertain_power |= external != "0"
            if name == "plan":
                if plan is not None:
                    raise ValueError("duplicate sleep plan")
                if first_plan is None:
                    first_plan = at - start
                plan = at
                depths[DEPTHS[int(depth)]] += 1
            else:
                panels[name] = panel == "1"
                soc[name] = int(pct) if int(age) <= 10000 and 0 <= int(pct) <= 100 else None
            continue
        if plan is None or event == "gap":
            raise ValueError("missing sleep transition")
        if event == "cancel":
            cancelled += 1
            plan = None
            continue
        wake = WAKE.fullmatch(event)
        (duration, a, d, cut, accepted, refused, varied, n, changes,
         uv, steps, rc, plug) = map(int, wake.groups()[:-1])
        reason = wake.groups()[-1]
        if duration > at - plan:
            raise ValueError("sleep outside its plan")
        plan = None
        sleep += duration
        reasons[reason] += 1
        waits += accepted
        if cut:
            cuts[CUTS[cut]] += 1
            cut_count += 1
        refused_count += refused
        uncertain_power |= plug != 0 or reason == "charger"
        # Overlapping counters. Never add them or fill gaps with the last sample.
        aosd = aosd + a if aosd is not None and 0 <= a <= duration else None
        ddr = ddr + d if ddr is not None and 0 <= d <= duration else None
        if rc == 0 and varied and 2 <= changes <= n and 0 < steps <= 3276700 and 0 < uv <= 6000000:
            # QBG channel 0. Scale is approximate (+/-15%), voltage is the
            # last good reading. We have no intra-window time series.
            energy_proxy += duration * (steps / 100) * 0.98 * (uv / 1_000_000)
            gauge_ms += duration
    if "on" not in panels:
        return None  # a valid prefix can end in a pending plan
    if plan is not None:
        raise ValueError("unmatched sleep plan")
    return {
        "off_at_ms": start, "off_ms": stop - start, "first_plan_ms": first_plan,
        "panel_off_ok": panels["off"], "panel_on_ok": panels["on"],
        "requested_depths": dict(depths), "psci_waits": waits, "cut_reasons": dict(cuts),
        "sleep_ms": sleep, "outside_sleep_ms": stop - start - sleep,
        "aosd_ms": aosd, "ddr_ms": ddr, "wake_reasons": dict(reasons),
        "cancelled": cancelled, "curtailed_cycles": cut_count, "deep_refusals": refused_count,
        "external_or_uncertain": uncertain_power,
        "off_soc_cached": soc["off"], "on_soc_cached": soc["on"],
        "sleep_gauge_mw": round(energy_proxy / sleep, 1)
        if sleep and gauge_ms == sleep and not uncertain_power else None,
    }


def _crossed_panels(events, wrapped):
    # The root-domain producer can start a plan while the screen worker
    # waits for the panel. Do not move its energy across a confirmed edge.
    crossed = set()
    pending = None
    prefix = wrapped
    for i, (at, event) in enumerate(events):
        if event.startswith("plan "):
            if pending is not None:
                raise ValueError("duplicate sleep plan")
            pending = i
            prefix = False
        elif event in ("gap", "cancel") or event.startswith("wake "):
            # An entry count mismatch also ends an outstanding plan.
            # Keep its crossings, including a plan lost at the ring prefix.
            # An apparently cancelled plan may still enter sleep after
            # lateCheck. A later unpaired gap can invalidate an already
            # closed panel interval. Its boundaries cannot be recovered.
            if pending is None and not prefix:
                raise ValueError("sleep outcome without a plan")
            if pending is not None and event.startswith("wake "):
                # A real entry followed by an immediate wake rounds down to 0 ms.
                if int(WAKE.fullmatch(event)[1]) > at - events[pending][0]:
                    raise ValueError("sleep outside its plan")
            start = 0 if pending is None else pending + 1
            crossed.update(j for j in range(start, i) if events[j][1].startswith(("on ", "off ")))
            pending = None
            prefix = False
    if pending is not None and any(e.startswith("on ") for _, e in events[pending+1:]):
        raise ValueError("screen resumed before sleep outcome was recorded")
    return crossed


def summarize(text):
    wrapped, events = _snapshot(text)
    crossed = _crossed_panels(events, wrapped)
    intervals = []
    excluded = []
    current = []
    mixed = False
    # Only a truncated prefix may have lost the matching screen-off.
    partial_prefix = wrapped
    for i, (at, event) in enumerate(events):
        if event.startswith("off "):
            partial_prefix = False
            mixed = i in crossed
            if current:
                raise ValueError("duplicate screen-off event")
            current.append((at, event))
        elif current:
            current.append((at, event))
            if event.startswith("on "):
                if mixed or i in crossed:
                    excluded.append({"off_at_ms": current[0][0], "on_at_ms": at,
                                     "reason": "sleep_crossed_panel"})
                else:
                    intervals.append(_interval(current))
                current = []
        elif event.startswith("on "):
            if not partial_prefix:
                raise ValueError("unmatched screen-on event")
            partial_prefix = False
    if current and not mixed:
        _interval(current)  # validate the open interval but never report it as complete
    result = {"wrapped": wrapped, "open": bool(current), "intervals": intervals}
    if excluded:
        result["excluded"] = excluded
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("log", type=Path)
    args = ap.parse_args()
    try:
        result = summarize(args.log.read_text(encoding="utf-8", errors="replace"))
    except (ValueError, OSError) as error:
        ap.error(str(error))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
