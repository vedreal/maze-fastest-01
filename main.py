"""Fastest maze shortest-path solver (Python 3.13, standard library only).

Reads the single test file /input/<id>.in (one or more grid mazes separated
by a blank line) and writes one shortest-path length per maze, or -1, to
/output/<id>.out.

Strategy (adaptive, chosen per maze):
  * Bucket A* (Dial buckets for f and f+2, depth-first tie-break, deferred
    away-moves) when the wall density suggests the Manhattan heuristic is
    useful, with a pop budget that only extends while f stays close to the
    Manhattan distance. This crushes open / sparse / lattice / lightly
    walled mazes where a monotone-ish path exists.
  * Otherwise bidirectional level BFS over a flat padded bytearray,
    expanding the smaller frontier, which handles perfect mazes, long
    serpentine corridors and small enclosed components.
  * If a BFS frontier grows large, switch to bitset BFS (the whole grid as
    one Python int, one level per big-int expansion), which handles open
    areas, random walls and no-path barriers; switch back to bidirectional
    BFS if the bitset frontier collapses.
"""
import os

# Prototype final solver (to become main.py)
TAB_LIST = bytes([1]*256)
_t=bytearray([1]*256)
for _a,_b in [(46,0),(83,2),(69,3)]: _t[_a]=_b
TAB_LIST=bytes(_t)
_t=bytearray(b'0'*256)
for _a in b'.SE': _t[_a]=49
TAB_BITS=bytes(_t)
_t=bytearray([1]*256); _t[46]=0
TAB_BASE=bytes(_t)   # '.'->0, everything else 1 (walls/newline/S/E)
_t=bytearray(range(256)); _t[48]=0; _t[49]=2
TAB_VIS=bytes(_t)    # '0'->0,'1'->2

def bi_loop(g,stride,fa,da,fb,db,switch_T=0,track_a=None,track_b=None,d=0):
    """Bidirectional level BFS. Returns int answer, or ('switch',side,fa,da,fb,db,track_a,track_b)
    if a frontier exceeds switch_T (and da,db < d)."""
    while fa and fb:
        if switch_T:
            if len(fa)>switch_T and da<d:
                return ('switch',0,fa,da,fb,db,track_a,track_b)
            if len(fb)>switch_T and db<d:
                return ('switch',1,fa,da,fb,db,track_a,track_b)
            if track_a is not None and len(track_a)>24000: track_a=None
            if track_b is not None and len(track_b)>24000: track_b=None
        if len(fa)<=len(fb):
            nxt=[];ap=nxt.append;da+=1;ta=track_a
            for p in fa:
                q=p-1;v=g[q]
                if v==0:
                    g[q]=2;ap(q)
                    if ta is not None: ta.append(q)
                elif v==3:return da+db
                q=p+1;v=g[q]
                if v==0:
                    g[q]=2;ap(q)
                    if ta is not None: ta.append(q)
                elif v==3:return da+db
                q=p-stride;v=g[q]
                if v==0:
                    g[q]=2;ap(q)
                    if ta is not None: ta.append(q)
                elif v==3:return da+db
                q=p+stride;v=g[q]
                if v==0:
                    g[q]=2;ap(q)
                    if ta is not None: ta.append(q)
                elif v==3:return da+db
            fa=nxt
        else:
            nxt=[];ap=nxt.append;db+=1;tb=track_b
            for p in fb:
                q=p-1;v=g[q]
                if v==0:
                    g[q]=3;ap(q)
                    if tb is not None: tb.append(q)
                elif v==2:return da+db
                q=p+1;v=g[q]
                if v==0:
                    g[q]=3;ap(q)
                    if tb is not None: tb.append(q)
                elif v==2:return da+db
                q=p-stride;v=g[q]
                if v==0:
                    g[q]=3;ap(q)
                    if tb is not None: tb.append(q)
                elif v==2:return da+db
                q=p+stride;v=g[q]
                if v==0:
                    g[q]=3;ap(q)
                    if tb is not None: tb.append(q)
                elif v==2:return da+db
            fb=nxt
    return -1

def astar(g,stride,Sp,Ep,sr,sc,er,ec,d,budget,max_budget=0,extend_delta=-1):
    """Bucket A* (Dial, f and f+2 buckets, DFS tie-break, deferred away-moves).
    Returns answer, -1, or None if pop budget exceeded."""
    best=[1000000000]*len(g)
    best[Sp]=0
    f=d
    cur=[Sp|((sr-er+2048)<<19)|((sc-ec+2048)<<31)]
    nxt=[]
    deferred=[]
    cur_pop=cur.pop;cur_append=cur.append
    nxt_append=nxt.append;deferred_append=deferred.append
    pops=0
    while True:
        if not cur:
            if deferred:
                for entry in deferred:
                    p=entry&524287;rr=((entry>>19)&4095)-2048;cc=(entry>>31)-2048
                    ng=f-((rr if rr>=0 else -rr)+(cc if cc>=0 else -cc))+1
                    base=entry-p
                    if cc>=0:
                        q=p+1
                        if ng<best[q] and g[q]!=1:
                            best[q]=ng;nxt_append(base+2147483648+q)
                    if cc<=0:
                        q=p-1
                        if ng<best[q] and g[q]!=1:
                            best[q]=ng;nxt_append(base-2147483648+q)
                    if rr>=0:
                        q=p+stride
                        if ng<best[q] and g[q]!=1:
                            best[q]=ng;nxt_append(base+524288+q)
                    if rr<=0:
                        q=p-stride
                        if ng<best[q] and g[q]!=1:
                            best[q]=ng;nxt_append(base-524288+q)
                deferred=[];deferred_append=deferred.append
            if not nxt:
                return -1
            cur=nxt;nxt=[];f+=2
            cur_pop=cur.pop;cur_append=cur.append;nxt_append=nxt.append
        entry=cur_pop()
        p=entry&524287;rr=((entry>>19)&4095)-2048;cc=(entry>>31)-2048
        gv=f-((rr if rr>=0 else -rr)+(cc if cc>=0 else -cc))
        if gv!=best[p]:
            continue
        pops+=1
        if pops>budget:
            if f-d<=extend_delta and budget<max_budget:
                budget=min(max_budget,budget*2)
            else:
                return None
        deferred_append(entry)
        ng=gv+1
        base=entry-p
        if cc<0:
            q=p+1
            if ng<best[q] and g[q]!=1:
                if q==Ep:return ng
                best[q]=ng;cur_append(base+2147483648+q)
        if cc>0:
            q=p-1
            if ng<best[q] and g[q]!=1:
                if q==Ep:return ng
                best[q]=ng;cur_append(base-2147483648+q)
        if rr<0:
            q=p+stride
            if ng<best[q] and g[q]!=1:
                if q==Ep:return ng
                best[q]=ng;cur_append(base+524288+q)
        if rr>0:
            q=p-stride
            if ng<best[q] and g[q]!=1:
                if q==Ep:return ng
                best[q]=ng;cur_append(base-524288+q)

def bitset_phase(chunk,stride,N,start,target,dist,visited_positions,switch_T):
    """Bitset BFS from start (dist already done, visited_positions in chunk coords,
    may be None meaning only start visited). Switches back to bi if frontier gets small."""
    if start<=N//2:
        rev=True;data=chunk[::-1];spos=start;epos=target
    else:
        rev=False;data=chunk;spos=N-1-start;epos=N-1-target
    open_mask=int(data.translate(TAB_BITS),2)
    if visited_positions is None:
        visited=1<<spos
    else:
        ascii_vis=bytearray(b'0'*N)
        if rev:
            for pos in visited_positions:
                ascii_vis[N-1-pos]=49
        else:
            for pos in visited_positions:
                ascii_vis[pos]=49
        visited=int(ascii_vis,2)
    u=open_mask^visited
    # first frontier = neighbours of visited set at dist+1
    f=((visited<<1)|(visited>>1)|(visited<<stride)|(visited>>stride))&u
    dist+=1
    tgt=1<<epos
    check_shift=epos>N//2
    # Frontier-size checkpoints: bit_count costs one pass over the grid
    # bits, so check less often on large grids.
    check_every=32 if N<60000 else 128
    next_check=dist+check_every
    while True:
        if not f:
            return -1
        if check_shift:
            if (f>>epos)&1:return dist
        elif f&tgt:
            return dist
        u^=f
        if dist>=next_check:
            next_check=dist+check_every
            if f.bit_count()<=switch_T//2:
                return bitset_to_bi(chunk,stride,N,rev,f,u,open_mask,dist,target)
        f=((f<<1)|(f>>1)|(f<<stride)|(f>>stride))&u
        dist+=1

def bitset_to_bi(chunk,stride,N,rev,f,u,open_mask,dist,target):
    visited=open_mask^u
    fa_ascii=format(f,'b')
    if len(fa_ascii)<N:fa_ascii='0'*(N-len(fa_ascii))+fa_ascii
    if rev:fa_ascii=fa_ascii[::-1]
    fa=[];p=fa_ascii.find('1')
    while p!=-1:
        fa.append(p+stride);p=fa_ascii.find('1',p+1)
    vis_ascii=format(visited,'b')
    if len(vis_ascii)<N:vis_ascii='0'*(N-len(vis_ascii))+vis_ascii
    if rev:vis_ascii=vis_ascii[::-1]
    vis_bytes=vis_ascii.encode().translate(TAB_VIS)
    base=chunk.translate(TAB_BASE)
    g=bytearray(b'\x01'*(N+2*stride))
    g[stride:stride+N]=bytearray((int.from_bytes(base,'big')|int.from_bytes(vis_bytes,'big')).to_bytes(N,'big'))
    g[target+stride]=3
    return bi_loop(g,stride,fa,dist,[target+stride],0)

def solve_maze(chunk):
    if chunk[-1]==10:
        chunk=chunk[:-1]
    w=chunk.find(b'\n')
    if w==-1:
        w=len(chunk)
    stride=w+1
    N=len(chunk)
    S=chunk.find(b'S');E=chunk.find(b'E')
    sr,sc=divmod(S,stride);er,ec=divmod(E,stride)
    d=abs(sr-er)+abs(sc-ec)
    if d==1:
        return 1
    # isolated endpoint check
    for pos,r,c in ((S,sr,sc),(E,er,ec)):
        ok=False
        if c>0 and chunk[pos-1]!=35:ok=True
        elif c<w-1 and chunk[pos+1]!=35:ok=True
        elif r>0 and chunk[pos-stride]!=35:ok=True
        elif pos+stride<N and chunk[pos+stride]!=35:ok=True
        if not ok:
            return -1
    g=bytearray(b'\x01'*(N+2*stride))
    g[stride:stride+N]=chunk.translate(TAB_LIST)
    Sp=S+stride;Ep=E+stride
    # A* attempt
    if N>=6000 and d>=50:
        sample=chunk[::17]
        density=sample.count(b'#')/len(sample)
        if density<=0.46:
            # Estimated bitset cost is d levels at level_cost us each; the
            # A* pop budget is a density-dependent fraction of that. The
            # budget only extends (up to alpha_max) while f stays within
            # extend_delta of the Manhattan distance, which separates
            # monotone-ish mazes from serpentines / barriers where f races
            # away from d.
            level_cost=0.7+N*0.00018
            if density==0:
                # No wall in the sample: almost certainly open, A* dives.
                alpha,alpha_max,extend_delta=0.80,1.20,8
            elif density<0.005:
                # A lone wall line / staircase: A* usually fails, cap waste.
                alpha,alpha_max,extend_delta=0.15,0.15,-1
            elif density<=0.03:
                alpha,alpha_max,extend_delta=0.25,0.60,8
            elif density<=0.28:
                alpha,alpha_max,extend_delta=0.35,1.10,16
            elif density<=0.38:
                alpha,alpha_max,extend_delta=0.18,0.35,8
            else:
                alpha,alpha_max,extend_delta=0.25,1.25,16
            budget=int(d*level_cost/2.6*alpha)
            max_budget=int(d*level_cost/2.6*alpha_max)
            if budget>=0.75*d and max_budget>=1.05*d:
                ans=astar(g,stride,Sp,Ep,sr,sc,er,ec,d,budget,max_budget,extend_delta)
                if ans is not None:
                    return ans
                # grid unchanged by astar (only best array), reuse g
    switch_T=4+N//3000
    track_a=[Sp];track_b=[Ep]
    res=bi_loop(g,stride,[Sp],0,[Ep],0,switch_T,track_a,track_b,d)
    if type(res) is int:
        return res
    _,side,fa,da,fb,db,track_a,track_b=res
    if side==0:
        visited=[p-stride for p in track_a] if track_a is not None else None
        if visited is None:
            # rebuild visited A positions from grid (rare: tracking capped)
            visited=[i for i in range(N) if g[i+stride]==2]
        return bitset_phase(chunk,stride,N,S,E,da,visited,switch_T)
    else:
        visited=[p-stride for p in track_b] if track_b is not None else None
        if visited is None:
            visited=[i for i in range(N) if g[i+stride]==3]
        return bitset_phase(chunk,stride,N,E,S,db,visited,switch_T)


def main():
    names=[n for n in os.listdir('/input') if n.endswith('.in')]
    if not names:
        names=os.listdir('/input')
    name=sorted(names)[0]
    with open('/input/'+name,'rb') as fh:
        data=fh.read()
    answers=[str(solve_maze(chunk)) for chunk in data.split(b'\n\n')]
    out_name=name[:-3]+'.out' if name.endswith('.in') else name+'.out'
    with open('/output/'+out_name,'w') as fh:
        fh.write('\n'.join(answers)+'\n')

if __name__=='__main__':
    main()
