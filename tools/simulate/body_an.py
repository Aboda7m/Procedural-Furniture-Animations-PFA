"""Rows of tools/simulate/hands.cpp: is the body still a body? Shares are of the driven arms' frames (or of all frames)."""
import csv, sys
N='frames arm bone locked folded snaps snap wrist wristMost back slides slide armIn armDeep bodyIn bodyDeep turns jerks jerk'.split()
print(f"{'':14}{'stages':>7} | bone  | locked folded  snaps/min (stages) most | wrist | behind | slides most | arm in it  most | body in it most | turns/min | jerks/min most")
for path in sys.argv[1:]:
    R=[dict(zip(N,map(float,r[25:]))) | {'id':r[0]} for r in csv.reader(open(path)) if len(r)==44]
    if not R: print(path,'nothing'); continue
    S=lambda k:sum(r[k] for r in R); M=lambda k:max(r[k] for r in R); a=max(S('arm'),1); f=max(S('frames'),1); m=len(R)*25/60
    print(f"{path.split('/')[-1][:-4]:14}{len(R):7} | {M('bone'):.3f} | {100*S('locked')/a:5.2f}% {100*S('folded')/a:5.2f}% {S('snaps')/m:6.2f} ({sum(r['snaps']>0 for r in R):4}) {M('snap'):4.0f} | {100*S('wrist')/a:4.2f}% | {100*S('back')/a:4.2f}% | {100*S('slides')/a:4.2f}% {M('slide'):4.0f} | {100*S('armIn')/a:5.2f}% {M('armDeep'):4.0f} | {100*S('bodyIn')/f:5.2f}% {M('bodyDeep'):4.0f} | {S('turns')/m:5.2f} | {S('jerks')/m:5.2f} {M('jerk'):4.0f}")
