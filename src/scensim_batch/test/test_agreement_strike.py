"""Agreement's box_gap component names each side's strike (scensim #411): a front strike on the
batch that is a flank strike on seats reads as such. Shown, not judged: `agree` is the
verdicts' agreement as before."""
from scensim_batch import agreement as AG


def judged(verdict, gap, strike=None):
    c = {"gap": gap, "entity": "walker", "frame": 10}
    if strike is not None:
        c["strike"] = strike
    return {"verdict": verdict, "closest": c}


def test_the_box_gap_component_shows_both_sides_strikes():
    out = AG._box_gap_component(judged("failed", -0.7, "side_never_ahead"),
                                judged("failed", -0.8, "front"))
    assert out["strike_seats"] == "side_never_ahead" and out["strike_batch"] == "front"
    assert out["agree"] is True                     # the verdicts agree; strikes are shown


def test_a_pass_has_no_strike():
    out = AG._box_gap_component(judged("passed", 1.2), judged("failed", -0.3, "front"))
    assert out["strike_seats"] is None and out["strike_batch"] == "front"
    assert out["agree"] is False
