"""Establish a stationary session without resetting/enabling the motor drivers."""
from stm32_link import LinkError
import pick_logic as pl


def prepare_idle(link, cancelled=lambda: False, log=lambda *a: None,
                 progress=lambda: None, max_attempts=None):
    # Only retry the read-only handshake. Never retry a movement or auto-clear ST.
    attempt = 0
    while True:
        if cancelled():
            return False
        progress()
        try:
            reply = link.command('?', expect=('READY',), timeout_ms=600)
            log('startup handshake', reply)
            break
        except LinkError as exc:
            attempt += 1
            log('startup waiting for controller', attempt, exc)
            if max_attempts is not None and attempt >= max_attempts:
                raise
            link.sleep_ms(150)
    if cancelled():
        return False
    # AT does not command motion. It prevents the legacy 3 s manual-mode brake
    # during slow camera/model loading and while the user confirms the origin.
    # EN would send 0xFB to all three drives, which must not happen on cold entry.
    reply = link.command('AT', expect=('OK',), timeout_ms=1000)
    log('startup idle mode', reply, 'no EN, MD or motion sent')
    return True


def finish_idle(link, log=lambda *a: None):
    """No manual-mode/motion commands have been issued by this app session."""
    for cmd in ('SL,%d,%d,%d,%d' % pl.DEFAULT_LIMITS, 'LM1', 'AT'):
        try:
            link.command(cmd, expect=('OK',), timeout_ms=1000)
        except Exception as exc:
            log('idle exit failed', cmd, exc)
    link.stop = True
