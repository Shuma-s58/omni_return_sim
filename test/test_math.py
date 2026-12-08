from omni_return_sim.math_core import render,estimate,correction

def test_reference_and_signs():
    z,_,y=estimate(render(0.,0.)); assert abs(z-3)<.04 and abs(y)<.01
    z2,_,y2=estimate(render(.2,.15)); x,y=correction((z,y),(z2,y2)); assert abs(x+.2)<.04 and abs(y+.15)<.02

def test_missing():
    assert estimate(render(0.,4.)) is None

def test_closed_loop():
    ref=estimate(render(0.,0.)); x,y=.2,-.15
    for _ in range(100):
        z,_,off=estimate(render(x,y)); dx,dy=correction((ref[0],ref[2]),(z,off)); x+=.08*dx; y+=.08*dy
    assert abs(x)<.035 and abs(y)<.035


def test_subpixel_precision():
    for x,y in [(0.,0.),(.123,.234),(-.217,-.163),(.007,.008)]:
        z,_,off=estimate(render(x,y))
        assert abs(z-(3.-x))<.002
        assert abs(off-y)<.002

def test_fast_correction_with_slip():
    import math
    from omni_return_sim.math_core import limit
    ref=estimate(render(0.,0.)); x,y=.2,.15; good=0
    for step in range(60):
        z,_,off=estimate(render(x,y)); e=correction((ref[0],ref[2]),(z,off))
        if math.hypot(*e)<.008:
            good+=1
            if good>=3: break
            continue
        good=0
        vx,vy=limit(tuple(2.8*a for a in e),.35)
        x+=.05*vx*(.8 if vx<0 else 1.)
        y+=.05*vy*(.8 if vy<0 else 1.)
    assert good>=3 and step*.05<2.5
    assert math.hypot(x,y)<.010
