import json,sys
def prof(t=4.5,L0=226.,x0=196.14,a=10.,w=9.5):
    import math;k=math.tan(math.radians(a));r=69.05
    top=r+t
    return dict(p=[(x0-.6*k,66.25),(x0+2.36,66.25),(x0+5.16,r),(L0+2,r),(L0+2,top),(x0+7.5,top),(x0+5,76),(x0-6,76),(x0-6,73.1),(x0+.45,73.1),(x0+.45,69.4)],kor=L0,w=w)
if __name__=='__main__':json.dump(prof(*[float(q) for q in sys.argv[1:]]),open('v4.json','w'))
