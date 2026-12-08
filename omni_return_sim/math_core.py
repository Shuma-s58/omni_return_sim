import math
import cv2
import numpy as np


def render(x,y,spacing=.66,fx=700.,width=800,height=600):
    img=np.full((height,width,3),65,np.uint8)
    img[height//2:]=95
    depth=3.-x
    if depth<=.15:
        return img
    for py in (spacing/2,-spacing/2):
        u=width/2-fx*(py-y)/depth
        half=fx*.035/depth
        top=height/2-fx*(1.65-.9)/depth
        bottom=height/2+fx*.9/depth
        # Fractional horizontal pixel coverage preserves subpixel centers.
        left, right = u-half, u+half
        xa, xb = max(0, math.floor(left-.5)), min(width, math.ceil(right+.5)+1)
        ya, yb = max(0, round(top)), min(height, round(bottom)+1)
        if xa >= xb or ya >= yb:
            continue
        columns = np.arange(xa, xb, dtype=float)
        coverage = np.clip(np.minimum(columns+.5, right)-np.maximum(columns-.5, left),0.,1.)
        roi = img[ya:yb,xa:xb]
        roi[:] = np.rint(roi + (250.-roi)*coverage[None,:,None]).astype(np.uint8)
    return img


def estimate(img,spacing=.66,fx=700.):
    gray=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
    _,mask=cv2.threshold(gray,235,255,cv2.THRESH_BINARY)
    n,_,stats,centers=cv2.connectedComponentsWithStats(mask)
    h,w=gray.shape
    candidates=[]
    for i in range(1,n):
        x,y,bw,bh,area=stats[i]
        if area>100 and bh>3*bw and x>0 and x+bw<w:
            # Recover fractional edge coverage from a central strip of the pole.
            # Local background from neighboring pixels, not world coordinates.
            lo, hi = max(0,x-2), min(w,x+bw+2)
            rows = gray[y+bh//4:y+3*bh//4,lo:hi].astype(float)
            profile = rows.mean(axis=0)
            background = min(profile[0],profile[-1])
            weights = np.maximum(profile-background,0.)
            candidates.append(float(np.dot(np.arange(lo,hi),weights)/weights.sum())
                              if weights.sum()>0 else float(centers[i,0]))
    if len(candidates)!=2:
        return None
    a,b=sorted(candidates)
    if b-a<5:
        return None
    z=fx*spacing/(b-a)
    px=(a+b)/2-w/2
    return z,px,px*z/fx


def correction(reference,current):
    # ROS body x forward, y left; optical u right.
    return current[0]-reference[0], reference[1]-current[1]


def limit(v,max_speed):
    n=math.hypot(*v)
    return tuple(a*min(1.,max_speed/max(n,1e-9)) for a in v)
