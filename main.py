from os import listdir

TBL = bytes(49 if i not in (35, 10) else 48 for i in range(256))


def plain(chunk, S, s, e):
    g = bytearray(b'#' * S + chunk + b'#' * S)
    s += S
    e += S
    g[s] = 1
    g[e] = 46
    frontier = [s]
    d = 0
    while frontier:
        d += 1
        nxt = []
        ap = nxt.append
        for p in frontier:
            n = p + 1
            if g[n] == 46:
                if n == e:
                    return d
                g[n] = 1
                ap(n)
            n = p - 1
            if g[n] == 46:
                if n == e:
                    return d
                g[n] = 1
                ap(n)
            n = p + S
            if g[n] == 46:
                if n == e:
                    return d
                g[n] = 1
                ap(n)
            n = p - S
            if g[n] == 46:
                if n == e:
                    return d
                g[n] = 1
                ap(n)
        frontier = nxt
    return -1


def astar(chunk, S, s, e, budget):
    # A* with Manhattan heuristic.  f = g + h changes by 0 (move toward E)
    # or +2 (move away), so two buckets suffice.  Within the current bucket
    # LIFO order plus pushing the direction that keeps the search near the
    # S-E diagonal last makes it dive along a shortest route when one is
    # near the diagonal, while the bucket order keeps it exact.
    g = bytearray(b'#' * S + chunk + b'#' * S)
    s += S
    e += S
    g[s] = 46
    g[e] = 46
    sr, sc = divmod(s, S)
    er, ec = divmod(e, S)
    f = abs(sr - er) + abs(sc - ec)
    cur = [s]
    nxt = []
    g[s] = 3
    pops = 0
    while cur:
        while cur:
            p = cur.pop()
            pops += 1
            if pops > budget:
                return None
            if g[p] == 1:
                continue
            if p == e:
                return f
            g[p] = 1
            r, c = divmod(p, S)
            dr = er - r
            dc = ec - c
            if abs(dr) >= abs(dc):
                n = p + 1
                v = g[n]
                if dc > 0:
                    if v == 46 or v == 2:
                        g[n] = 3
                        cur.append(n)
                elif v == 46:
                    g[n] = 2
                    nxt.append(n)
                n = p - 1
                v = g[n]
                if dc < 0:
                    if v == 46 or v == 2:
                        g[n] = 3
                        cur.append(n)
                elif v == 46:
                    g[n] = 2
                    nxt.append(n)
                n = p + S
                v = g[n]
                if dr > 0:
                    if v == 46 or v == 2:
                        g[n] = 3
                        cur.append(n)
                elif v == 46:
                    g[n] = 2
                    nxt.append(n)
                n = p - S
                v = g[n]
                if dr < 0:
                    if v == 46 or v == 2:
                        g[n] = 3
                        cur.append(n)
                elif v == 46:
                    g[n] = 2
                    nxt.append(n)
            else:
                n = p + S
                v = g[n]
                if dr > 0:
                    if v == 46 or v == 2:
                        g[n] = 3
                        cur.append(n)
                elif v == 46:
                    g[n] = 2
                    nxt.append(n)
                n = p - S
                v = g[n]
                if dr < 0:
                    if v == 46 or v == 2:
                        g[n] = 3
                        cur.append(n)
                elif v == 46:
                    g[n] = 2
                    nxt.append(n)
                n = p + 1
                v = g[n]
                if dc > 0:
                    if v == 46 or v == 2:
                        g[n] = 3
                        cur.append(n)
                elif v == 46:
                    g[n] = 2
                    nxt.append(n)
                n = p - 1
                v = g[n]
                if dc < 0:
                    if v == 46 or v == 2:
                        g[n] = 3
                        cur.append(n)
                elif v == 46:
                    g[n] = 2
                    nxt.append(n)
        f += 2
        cur, nxt = nxt, []
    return -1


def bidir(chunk, S, s, e, budget):
    # Bidirectional BFS, expanding the smaller frontier a level at a time.
    # The first level that touches the other side's visited cells contains
    # an optimal meeting cell; its other-side distance is found by scanning
    # the other side's frontier history from level 0 upward.
    g = bytearray(b'#' * S + chunk + b'#' * S)
    s += S
    e += S
    g[s] = 1
    g[e] = 2
    fa = [s]
    fb = [e]
    da = db = 0
    ha = [fa]
    hb = [fb]
    pops = 0
    while fa and fb:
        if len(fa) <= len(fb):
            da += 1
            nxt = []
            ap = nxt.append
            meet = []
            for p in fa:
                pops += 1
                n = p + 1
                v = g[n]
                if v == 46:
                    g[n] = 1
                    ap(n)
                elif v == 2:
                    meet.append(n)
                n = p - 1
                v = g[n]
                if v == 46:
                    g[n] = 1
                    ap(n)
                elif v == 2:
                    meet.append(n)
                n = p + S
                v = g[n]
                if v == 46:
                    g[n] = 1
                    ap(n)
                elif v == 2:
                    meet.append(n)
                n = p - S
                v = g[n]
                if v == 46:
                    g[n] = 1
                    ap(n)
                elif v == 2:
                    meet.append(n)
            if meet:
                ms = set(meet)
                for lvl, lst in enumerate(hb):
                    if not ms.isdisjoint(lst):
                        return da + lvl
            if pops > budget:
                return None
            fa = nxt
            ha.append(fa)
        else:
            db += 1
            nxt = []
            ap = nxt.append
            meet = []
            for p in fb:
                pops += 1
                n = p + 1
                v = g[n]
                if v == 46:
                    g[n] = 2
                    ap(n)
                elif v == 1:
                    meet.append(n)
                n = p - 1
                v = g[n]
                if v == 46:
                    g[n] = 2
                    ap(n)
                elif v == 1:
                    meet.append(n)
                n = p + S
                v = g[n]
                if v == 46:
                    g[n] = 2
                    ap(n)
                elif v == 1:
                    meet.append(n)
                n = p - S
                v = g[n]
                if v == 46:
                    g[n] = 2
                    ap(n)
                elif v == 1:
                    meet.append(n)
            if meet:
                ms = set(meet)
                for lvl, lst in enumerate(ha):
                    if not ms.isdisjoint(lst):
                        return db + lvl
            if pops > budget:
                return None
            fb = nxt
            hb.append(fb)
    return -1


def bitset(chunk, S, s, e):
    # BFS a level at a time over a Python int used as a bit set, one bit per
    # byte of the maze text (newlines are wall bits, so moves cannot wrap).
    if s > e:
        s, e = e, s
    avail = int(chunk[::-1].translate(TBL), 2)
    f = 1 << s
    target = 1 << e
    avail ^= f
    d = 0
    while True:
        d += 1
        f = ((f << 1) | (f >> 1) | (f << S) | (f >> S)) & avail
        if f & target:
            return d
        if not f:
            return -1
        avail ^= f


def solve(chunk):
    nl = chunk.find(10)
    C = nl if nl >= 0 else len(chunk)
    S = C + 1
    s = chunk.find(83)
    e = chunk.find(69)
    sr, sc = divmod(s, S)
    er, ec = divmod(e, S)
    h0 = abs(sr - er) + abs(sc - ec)
    if h0 == 1:
        return 1
    R = (len(chunk) + 1) // S
    N = R * C
    if N <= 400:
        return plain(chunk, S, s, e)
    L = len(chunk)
    step = (L // 1024) | 1
    samp = chunk[::step]
    samp2 = chunk[step // 2::step]
    dens = (samp.count(35) + samp2.count(35)) / (len(samp) + len(samp2))
    if dens >= 0.44:
        return plain(chunk, S, s, e)
    aspect = R / C if R > C else C / R
    if dens < 0.08:
        cap = 14000
    elif dens < 0.28:
        cap = 50000
    elif dens < 0.40:
        cap = 140000
    else:
        cap = 90000
    budget = min(cap, 6000 + N // 2)
    if aspect > 8:
        budget = min(budget, 12000)
    ans = astar(chunk, S, s, e, budget)
    if ans is not None:
        return ans
    if dens < 0.28 or aspect > 8:
        ans = bidir(chunk, S, s, e, min(85000, 6000 + N // 2))
        if ans is not None:
            return ans
    if dens < 0.32 and aspect <= 8 and h0 <= 2600:
        return bitset(chunk, S, s, e)
    return plain(chunk, S, s, e)


def main():
    name = listdir('/input')[0]
    with open('/input/' + name, 'rb') as fh:
        data = fh.read()
    if data.endswith(b'\n'):
        data = data[:-1]
    out = '\n'.join(str(solve(chunk)) for chunk in data.split(b'\n\n'))
    if name.endswith('.in'):
        name = name[:-2] + 'out'
    else:
        name = name + '.out'
    with open('/output/' + name, 'wb') as fh:
        fh.write(out.encode() + b'\n')


main()
