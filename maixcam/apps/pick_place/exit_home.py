"""Exit-only return to an already established origin; never redefines zero."""

from stm32_link import LinkError
import pick_logic as pl


def return_home(link, calib, zero_confirmed, faulted, wait_reply, wait_ms,
                move_timeout_ms=15000, settle_ms=300, log=lambda *a: None):
    """Return True after safe lift and confirmed software (0,0), or skip safely.

    Call only after the current motion and its settling time have completed.
    wait_ms must keep heartbeats alive and ignore further normal EXIT taps.
    Any failure propagates to the caller, which must latch ST and not resume.
    """
    if faulted or getattr(link, "stopped", False) or not zero_confirmed:
        log("exit_home skipped: fault/estop/unconfirmed zero")
        return False
    if not calib or calib.get("lift_safe_us") is None:
        log("exit_home skipped: missing safe height")
        return False
    safe = calib["lift_safe_us"]
    if isinstance(safe, bool) or not isinstance(safe, (int, float)) or not 500 <= safe <= 2500:
        raise LinkError("exit_home: invalid safe height")
    if not pl.in_limits(pl.limits_for(calib), 0, 0):
        raise LinkError("exit_home: origin outside soft limits")
    pos = link.query_pos(timeout_ms=1000)
    if pos is None:
        raise LinkError("exit_home: no current position")
    sv = link.query_sv(timeout_ms=1000)
    if not sv or len(sv) < 2 or not 500 <= sv[1] <= 2500:
        raise LinkError("exit_home: unknown lift position")
    # Query the actual PWM, not the previous target cached by the application.
    # An OK reply acknowledges the command before the servo slew has finished.
    wait_reply("SP2,%d" % int(safe), ("OK",), 1000)
    slew = 1.5 if int(safe) > sv[1] else 2.0
    wait_ms(int(abs(int(safe) - sv[1]) / slew) + 150)
    raised = link.query_sv(timeout_ms=1000)
    if not raised or raised[1] != int(safe):
        raise LinkError("exit_home: safe lift PWM not confirmed")
    if pos[:2] != (0, 0):
        wait_reply("GX,0,0", ("DONE",), move_timeout_ms)
        wait_ms(settle_ms)
    got = link.query_pos(timeout_ms=1000)
    if got is None or got[:2] != (0, 0) or got[2] != pos[2]:
        raise LinkError("exit_home: position/slot verification failed: %r" % (got,))
    log("exit_home complete: software position", got, "physical alignment needs visual check")
    return True


def cleanup(link, faulted, log=lambda *a: None):
    """Best effort cleanup: a failed step cannot suppress the following steps."""
    commands = ["JGS"]
    if faulted:
        commands.append("ST")
    commands += ["SP1,0", "SL,%d,%d,%d,%d" % pl.DEFAULT_LIMITS, "LM1"]
    if not faulted and not getattr(link, "stopped", False):
        commands.append("AT")
    for cmd in commands:
        try:
            link.command(cmd, timeout_ms=1000)
        except Exception as exc:
            log("exit cleanup failed", cmd, exc)
    link.stop = True
