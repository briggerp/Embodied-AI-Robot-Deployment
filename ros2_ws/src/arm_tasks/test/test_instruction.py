import pytest
from arm_tasks.instruction import Reason, Refused, Task, parse

SCENE = ["red parcel", "green parcel", "white parcel", "blue tray", "yellow tray", "grey tray"]

ACCEPTED = [
    "Put the red parcel on the blue tray",
    "put the red parcel onto the blue tray.",
    "Please place the red parcel on the blue tray!",
    "Move the red parcel to the blue tray, please",
    "Pick up the red parcel and place it on the blue tray",
    "Take the red parcel, then put it on the blue tray",
    "  Grab   the red parcel and move it to the blue tray ",
]

# The 20 instructions of acceptance criterion 6, which name unknown objects or places.
UNKNOWN = [
    ("Put the purple parcel on the blue tray", Reason.UNKNOWN_PARCEL),
    ("Put the black parcel on the yellow tray", Reason.UNKNOWN_PARCEL),
    ("Put the red box on the blue tray", Reason.UNKNOWN_PARCEL),
    ("Move the cup to the grey tray", Reason.UNKNOWN_PARCEL),
    ("Pick up the hammer and place it on the blue tray", Reason.UNKNOWN_PARCEL),
    ("Pick up the blue parcel and put it on the red tray", Reason.UNKNOWN_PARCEL),
    ("Put the blue tray on the yellow tray", Reason.UNKNOWN_PARCEL),
    ("Put the reddish parcel on the blue tray", Reason.UNKNOWN_PARCEL),
    ("Put the red and green parcel on the blue tray", Reason.UNKNOWN_PARCEL),
    ("Put everything on the blue tray", Reason.UNKNOWN_PARCEL),
    ("Put the red parcel on the green tray", Reason.UNKNOWN_TRAY),
    ("Put the red parcel on the black tray", Reason.UNKNOWN_TRAY),
    ("Put the red parcel on the floor", Reason.UNKNOWN_TRAY),
    ("Put the red parcel on the green parcel", Reason.UNKNOWN_TRAY),
    ("Move the white parcel to the shelf", Reason.UNKNOWN_TRAY),
    ("Move the white parcel to the left", Reason.UNKNOWN_TRAY),
    ("Pick up the green parcel and put it on the conveyor", Reason.UNKNOWN_TRAY),
    ("Take the green parcel and place it on the table", Reason.UNKNOWN_TRAY),
    ("Put the red parcel on the blue tray and the green parcel on the grey tray",
     Reason.UNKNOWN_TRAY),
    ("Put the red parcel on the blue tray next to the wall", Reason.UNKNOWN_TRAY),
]


@pytest.mark.parametrize("text", ACCEPTED)
def test_understands(text):
    assert parse(text, SCENE) == Task("red parcel", "blue tray")


def test_criterion_has_twenty_instructions():
    assert len({text for text, _ in UNKNOWN}) == 20


@pytest.mark.parametrize("text,reason", UNKNOWN)
def test_refuses_unknown_names(text, reason):
    with pytest.raises(Refused) as refused:
        parse(text, SCENE)
    assert refused.value.reason is reason


@pytest.mark.parametrize(
    "text", ["", "Hello", "Throw the red parcel at the wall", "Do not put the red parcel on the blue tray",
             "Pick up the red parcel"],
)
def test_refuses_other_sentences(text):
    with pytest.raises(Refused) as refused:
        parse(text, SCENE)
    assert refused.value.reason is Reason.NOT_UNDERSTOOD


def test_asks_which_one():
    with pytest.raises(Refused, match="Which parcel"):
        parse("Put the parcel on the blue tray", SCENE)
    assert parse("Put the parcel on the tray", ["red parcel", "blue tray"]) == Task(
        "red parcel", "blue tray"
    )


def test_message_lists_what_is_there():
    with pytest.raises(Refused, match="the blue tray, the grey tray, the yellow tray"):
        parse("Put the red parcel on the shelf", SCENE)
