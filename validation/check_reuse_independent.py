"""Independent constructed LP tests of the IAPR direction rules; not MATLAB or wireless simulation."""
import numpy as np
from scipy.optimize import linprog
from itertools import product, combinations

def fixture(n=1,blocked=False):
    raw=np.tile([.4,.1,.1,.4],n); S=len(raw)
    A=np.diag(np.tile([10,100,100,10],n)); B=np.zeros((S,S))
    L=np.diag(np.tile([5,10,10,5] if blocked else [5,.1,.1,5],n))
    Q=np.kron(np.eye(n),[[1,1,0,0],[0,0,1,1]])
    U=np.kron(np.eye(n),[[1,0,1,0],[0,1,0,1]])
    return raw,A,B,L,Q,U,np.repeat(np.arange(n),4),np.tile([0,0,1,1],n),np.repeat(np.arange(n)*2,4)+np.tile([0,1,0,1],n)

def R(m,p):
    _,A,B,*_=m;return np.log2(1+A@p)-np.log2(1+B@p)

def directions(m,off):
    raw,A,B,L,Q,U,uav,band,user=m; cap=np.full(len(raw),.5)
    cost=L.T@(1+np.maximum(0,L@raw-1)); marg=(np.diag(A)/(1+A@raw)-np.diag(B)/(1+B@raw))/np.log(2)
    out=[]
    for u in np.unique(uav):
        for k,l in combinations(np.unique(user[uav==u]),2):
            pairs=[(np.flatnonzero((user==k)&(band==b)),np.flatnonzero((user==l)&(band==b))) for b in (0,1)]
            ss=[];rr=[];mandatory=[]
            for x,y in pairs:
                if not len(x) or not len(y):continue
                x,y=x[0],y[0]
                if not(off[x] or off[y]):continue
                if off[x]!=off[y]:s,r=(x,y) if off[x] else (y,x)
                elif cost[x]>cost[y]+1e-12 or (abs(cost[x]-cost[y])<=1e-12 and marg[y]>marg[x]):s,r=x,y
                elif cost[y]>cost[x]+1e-12 or marg[x]>marg[y]:s,r=y,x
                else:continue
                if raw[s]<=1e-7 or cap[r]-raw[r]<=1e-7:continue
                ss.append(s);rr.append(r);mandatory.append(True)
            if not ss:continue
            if len(ss)==1:
                x,y=pairs[1-band[ss[0]]]
                if len(x) and len(y):
                    x,y=x[0],y[0]
                    if not off[x] and not off[y]:
                        s,r=(y,x) if user[ss[0]]==k else (x,y)
                        if raw[s]>1e-7 and cap[r]-raw[r]>1e-7:ss.append(s);rr.append(r);mandatory.append(False)
            ss,rr,mandatory=np.array(ss),np.array(rr),np.array(mandatory)
            score=np.minimum(raw[ss],cap[rr]-raw[rr])*(np.maximum(0,marg[rr])+np.maximum(0,cost[ss]-cost[rr])/np.maximum(1,cost[ss]))
            out.append((ss,rr,mandatory,score,(k,l)))
    return out

def lp(m,anchor,lo,hi,le=(),leR=(),eq=(),eqR=(),maps=(),floors=(),power=None,retain=True):
    raw,A,B,L,Q,U,*_=m; S=len(raw);caps=np.full(S,.5)
    rows=[];rhs=[];AE=[];BE=[];zero=np.zeros(S)
    def add(x,y): rows.append(x);rhs.append(y)
    for row in L:add(np.r_[row*caps,zero],1)
    for row in Q:add(np.r_[row*caps,zero],.5)
    for row,v in zip(le,leR):add(np.r_[row*caps,zero],v)
    for row,v in zip(eq,eqR):AE.append(np.r_[row*caps,zero]);BE.append(v)
    if power is not None:add(np.r_[-caps,zero],-power)
    for s in range(S):
        t=1+(A@anchor)[s];tm=1+(A@caps)[s]
        ks=np.unique(np.clip([1,np.sqrt(t),.8*t,.98*t,t,1.02*t,1.2*t,np.sqrt(t*tm),tm],1,tm))
        if len(ks)==1:add(np.r_[zero,np.eye(S)[s]],np.log(ks[0]))
        for l,h in zip(ks[:-1],ks[1:]):
            slope=(np.log(h)-np.log(l))/(h-l)
            add(np.r_[-slope*A[s]*caps,np.eye(S)[s]],np.log(l)+slope*(1-l))
    D=1+B@anchor;unit=np.ones(S)/np.log(2)
    rlin=(B*caps)*(unit/D)[:,None];rconst=unit*(-np.log(D)+(B@anchor)/D)
    for row,v in zip(maps,floors):add(np.r_[row@rlin,-row*unit],row@rconst-v)
    cost=np.r_[-caps,zero] if retain else np.r_[(B*caps).T@(unit/D),-unit]
    x=linprog(cost,A_ub=rows,b_ub=rhs,A_eq=AE or None,b_eq=BE or None,bounds=list(zip(lo/caps,hi/caps))+[(None,None)]*S,method='highs')
    return x.x[:S]*caps if x.success else None

def exact_reference(raw,L,lo):
    assert np.all(L>=0) and np.all((L>0).sum(axis=0)<=1)
    p=raw.copy()
    for row in L:
        if row@p<=1+1e-9:continue
        idx=np.flatnonzero((row>0)&(raw>lo))
        p[idx]=lo[idx]; fixed=row@p
        assert fixed<=1+1e-9
        remaining=max(0,1-1e-10-fixed)
        for i in idx[np.argsort(row[idx],kind='stable')]:
            add=min(raw[i]-lo[i],remaining/row[i]);p[i]=lo[i]+add
            remaining=max(0,remaining-row[i]*add)
    assert np.all(L@p<=1+1e-8) and np.all(p>=lo) and np.all(p<=raw)
    return p

def test(m,off,maxiter=4):
    raw,A,B,L,Q,U,uav,band,user=m;S=len(raw);E=np.eye(S);calls=0
    lo0=raw*(~off);hi0=raw.copy()
    base=exact_reference(raw,L,lo0)
    q=lp(m,base,lo0,hi0,power=base.sum()-1e-8,retain=False);calls+=1
    if q is not None and R(m,q).sum()>=R(m,base).sum()-1e-8:base=q
    pats=directions(m,off);matched=[];seen=set()
    for pat in sorted(pats,key=lambda p:-p[3].sum()):
        if seen.intersection(pat[4]):continue
        matched.append(pat);seen.update(pat[4])
    if not matched:return base,base,[],calls
    ss,rr,mandatory,score=[np.concatenate([p[i] for p in matched]) for i in range(4)]
    plans=[(ss,rr)]
    if not mandatory.all():plans.append((ss[mandatory],rr[mandatory]))
    if mandatory.sum()>1:
        idx=np.where(mandatory)[0];i=idx[np.argmax(score[idx])];plans.append((ss[[i]],rr[[i]]))
    used=0;rawR=R(m,raw);br=R(m,base)
    def valid(p,lo,hi,kw,ss,rr):
        if p is None:return False
        gain=p[rr]-raw[rr];loss=raw[ss]-p[ss];r=R(m,p)
        return (np.all(L@p<=1+1e-8) and np.all(Q@p<=.5+1e-8) and np.all(p>=lo-1e-8) and np.all(p<=hi+1e-8) and np.all(kw['maps']@r>=kw['floors']-1e-7) and p.sum()>=kw['power']-1e-8 and np.all(gain>=9e-8) and np.all(loss>=gain-1e-8) and np.all(np.abs(loss[~off[ss]]-gain[~off[ss]])<=1e-8) and np.all(r[rr]>rawR[rr]+1e-8))
    for j,(ss,rr) in enumerate(plans):
        if used>=maxiter:break
        lo=lo0.copy();hi=hi0.copy();lo[ss]=0;hi[ss]=raw[ss]-1e-7;lo[rr]=raw[rr]+1e-7;hi[rr]=.5
        le=E[ss]+E[rr];leR=raw[ss]+raw[rr];pair=np.unique(user[np.r_[ss,rr]]);rec=np.unique(user[rr])
        kw=dict(le=le,leR=leR,eq=le[~off[ss]],eqR=leR[~off[ss]],maps=np.vstack([U[pair],U[rec],E[rr],np.ones((1,S))]),floors=np.r_[(U@br)[pair],np.maximum((U@rawR)[rec],(U@br)[rec]),rawR[rr]+1e-7,br.sum()],power=base.sum()-1e-8)
        p=lp(m,raw,lo,hi,**kw);used+=1
        if not valid(p,lo,hi,kw,ss,rr) and j==0 and used<maxiter and np.max(abs(raw-base))>1e-9:
            p=lp(m,base,lo,hi,**kw);used+=1
        if not valid(p,lo,hi,kw,ss,rr):continue
        kw['power']=max(kw['power'],p.sum()-1e-8)
        while used<maxiter:
            q=lp(m,p,lo,hi,**kw,retain=False);used+=1
            if not valid(q,lo,hi,kw,ss,rr) or R(m,q).sum()<R(m,p).sum()-1e-8 or np.max(abs(q-p))<1e-9:break
            p=q
        assert np.all(band[ss]==band[rr]) and np.all(uav[ss]==uav[rr])
        assert np.all(Q@(raw-p)>=-1e-8) and np.isclose(np.maximum(p-raw,0).sum(),(p[rr]-raw[rr]).sum())
        return base,p,list(zip(ss,rr)),calls+used
    return base,base,[],calls+used

if __name__=='__main__':
    m=fixture();flags=[(1,0),(0,1),(1,1),(0,0)]
    for f,g in product(flags,repeat=2):
        off=np.array([f[0],g[0],f[1],g[1]],bool);pp=directions(m,off)
        assert len(pp)<=1
        if not off.any():assert not pp
        if (f,g) in ((flags[0],flags[1]),(flags[1],flags[0])):assert len(pp)==1 and len(pp[0][0])==2
        for ss,rr,mandatory,_,_ in pp:
            assert np.all(m[7][ss]==m[7][rr]) and np.all(off[ss[mandatory]])
            assert np.all(m[8][ss]!=m[8][rr])
    print('16 ordered case-rule checks passed')
    for n in [1,2,3]:
        m=fixture(n);off=np.tile([True,False,False,True],n);base,p,moves,calls=test(m,off)
        assert len(moves)==2*n and abs(p.sum()-m[0].sum())<1e-6 and calls<=5
        assert np.all(m[5]@R(m,p)>=m[5]@R(m,m[0])-1e-7) and R(m,p).sum()>R(m,base).sum()
        print(f'{n} simultaneous reciprocal pairs: conservation, protection, rate floors passed; {calls} LP calls')
    m=fixture(blocked=True);base,p,moves,calls=test(m,np.ones(4,bool));assert not moves and np.allclose(base,p) and calls<=5
    print(f'Blocked reuse: feasible reduction-only fallback passed; {calls} LP calls')

    # Compare analytic reference with independent LP optimum on random
    # nonnegative, one-receiver-per-stream leakage matrices.
    rng=np.random.default_rng(20261215)
    for j in range(500):
        S=int(rng.integers(2,25)); rows=int(rng.integers(1,10))
        raw=rng.random(S)*.5;L=np.zeros((rows,S))
        L[rng.integers(rows,size=S),np.arange(S)]=10**rng.uniform(-3,5,S)
        off=np.any(L[L@raw>1+1e-9,:]>0,axis=0)&(raw>0)
        lo=raw*(~off);p=exact_reference(raw,L,lo)
        res=linprog(-np.ones(S),A_ub=L,b_ub=np.ones(rows),bounds=list(zip(lo,raw)),method='highs')
        assert res.success and abs(p.sum()+res.fun)<1e-7, (j,res.message)
        assert np.array_equal(p[~off],raw[~off])
    print('500 randomized analytic reference vs HiGHS LP optimum checks passed')
    raw=np.array([.4,.1,.1,.4]);L=np.array([[5,2,0,0],[0,0,10*(1+5e-10),0],[0,0,0,.1]])
    lo=raw*np.array([0,0,1,1]);p=exact_reference(raw,L,lo)
    assert np.allclose(p,[.16,.1,.1,.4]) and np.array_equal(p[2:],raw[2:])
    L[0,:2]=[1e12,1e8];p=exact_reference(raw,L,lo)
    assert p[0]<1e-12 and abs(p[1]-1e-8)<1e-14
    print('Near-threshold fixed safe streams and extreme leakage checks passed')
