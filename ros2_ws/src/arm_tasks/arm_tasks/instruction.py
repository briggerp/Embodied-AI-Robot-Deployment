"""Turns an instruction such as "Put the red parcel on the blue tray" into a task.

The arm must not move for an instruction it did not fully understand, so anything outside
the few supported sentence forms is refused with a reason.
"""

import re
from dataclasses import dataclass
from enum import Enum


@dataclass(frozen=True)
class Task:
    parcel: str
    tray: str


class Reason(Enum):
    NOT_UNDERSTOOD = "not understood"
    UNKNOWN_PARCEL = "unknown parcel"
    UNKNOWN_TRAY = "unknown tray"
    AMBIGUOUS = "ambiguous"


class Refused(Exception):
    def __init__(self, reason, message):
        super().__init__(message)
        self.reason = reason


_FORMS = [
    re.compile(r"(?:put|place|move|set) (?P<parcel>.+?) (?:onto|on|to) (?P<tray>.+)"),
    re.compile(
        r"(?:pick up|pick|take|grab) (?P<parcel>.+?),? (?:and )?(?:then )?"
        r"(?:put|place|move|set) it (?:onto|on|to) (?P<tray>.+)"
    ),
]


def parse(instruction, objects):
    """Return the Task for an instruction, or raise Refused.

    `objects` holds the names of everything in the scene, such as "red parcel".
    """
    text = " ".join(instruction.lower().split()).rstrip(".!")
    text = re.sub(r"^please |,? please$", "", text)
    for form in _FORMS:
        match = form.fullmatch(text)
        if match:
            return Task(
                parcel=_find(match["parcel"], "parcel", Reason.UNKNOWN_PARCEL, objects),
                tray=_find(match["tray"], "tray", Reason.UNKNOWN_TRAY, objects),
            )
    raise Refused(
        Reason.NOT_UNDERSTOOD,
        'I only understand instructions like "Put the red parcel on the blue tray".',
    )


def _find(phrase, kind, unknown, objects):
    name = re.sub(r"^(?:the|a|an) ", "", phrase)
    known = sorted(item for item in objects if item.endswith(f" {kind}"))
    if name in known:
        return name
    if name == kind:
        if len(known) == 1:
            return known[0]
        if known:
            raise Refused(Reason.AMBIGUOUS, f"Which {kind}? There is {_list(known)}.")
    raise Refused(unknown, f'There is no {kind} called "{name}". There is {_list(known)}.')


def _list(names):
    return ", ".join(f"the {name}" for name in names) or "nothing to choose from"
