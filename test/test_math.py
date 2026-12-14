from omni_return_sim.math_core import render,estimate,correction

def test_reference_and_signs():
    z,_,y=estimate(render(0.,0.)); assert abs(z-3)<.04 and abs(y)<.01
    z2,_,y2=estimate(render(.2,.15)); x,y=correction((z,y),(z2,y2)); assert abs(x+.2)<.04 and abs(y+.15)<.02

def test_missing():
    assert estimate(render(0.,4.)) is None

def test_subpixel_precision():
    for x,y in [(0.,0.),(.123,.234),(-.217,-.163),(.007,.008)]:
        z,_,off=estimate(render(x,y))
        assert abs(z-(3.-x))<.002
        assert abs(off-y)<.002

def test_fixed_correction_direction_and_duration():
    import math
    dx,dy=correction((3.,0.),(2.85,.10))
    assert math.isclose(dx,-.15) and math.isclose(dy,-.10)
    duration=math.hypot(dx,dy)/.05
    vx,vy=dx/duration,dy/duration
    assert math.isclose(duration,3.605551275463989)
    assert math.isclose(math.hypot(vx,vy),.05)
