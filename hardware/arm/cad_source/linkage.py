"""Go2-style knee drive: knee motor coaxial with hip pitch axis, crank + pull-rod to a
lever on the calf. 4-bar in thigh frame (u along thigh hip->knee, w toward front)."""
import math
def solve(f_deg, L1=120.0, a=20.0, b=24.0, c=None):
    """crank angle theta (deg) for knee flexion f (deg). f=0 straight leg."""
    if c is None: c=math.hypot(L1,b-a)
    f=math.radians(f_deg)
    Q=(L1-b*math.cos(f), -b*math.sin(f))          # lever pin
    d=math.hypot(*Q)
    # circle(O,a) ∩ circle(Q,c)
    x=(a*a-c*c+d*d)/(2*d); h2=a*a-x*x
    if h2<0: return None
    h=math.sqrt(h2); ex=(Q[0]/d,Q[1]/d)
    sols=[(x*ex[0]-s*h*ex[1], x*ex[1]+s*h*ex[0]) for s in (1,-1)]
    P=min(sols,key=lambda p:p[1])                  # branch on the back side (w<0)
    return math.degrees(math.atan2(P[1],P[0]))%360, P, Q
def ratio(f_deg, **kw):
    e=0.01
    t1=solve(f_deg-e,**kw)[0]; t2=solve(f_deg+e,**kw)[0]
    return abs((t2-t1)/(2*e))                      # d(crank)/d(knee) = torque multiplication
if __name__=="__main__":
    for a,b in ((20,24),(22,24),(20,22),(22,22),(18,24)):
        print(f"crank {a} lever {b}:  f: ratio | crank angle")
        row=[]
        for f in range(30,141,10):
            th,P,Q=solve(f,a=a,b=b)
            # transmission angles
            row.append(f"{f}:{ratio(f,a=a,b=b):.2f}|{th:.0f}")
        print("   "+"  ".join(row))
