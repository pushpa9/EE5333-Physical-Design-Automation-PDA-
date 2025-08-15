#!/usr/bin/env python3

import random

class Clause:
    def __init__(self, vl):
        self._vars = [v for v in vl]
        self._vact = [True for v in vl]
        self._nact = len(self._vars)
        self._val  = None # None for not decided; False/True for evaled to False/True

    def eval(self, m):
        self._nact = 0
        satisfied = False
        for i, v in enumerate(self._vars):
            var = abs(v)
            if m[var] is not None:
                if (v > 0 and m[var]) or (v < 0 and not m[var]):
                    self._vact[i] = False
                    satisfied = True
                else:
                    self._vact[i] = False
            else:
                self._vact[i] = True
                self._nact += 1 
        if satisfied:
            self._val = True
        elif self._nact == 0:
            self._val = False
        else:
            self._val = None
        return self._val

    def getUnitVal(self):
        if self._nact == 1:
            for i in range(len(self._vars)):
                if self._vact[i]:
                    return self._vars[i]
        return None
  
    def propagate(self, m):
        self._vact = [True for v in self._vars]
        self._val = self.eval(m)
        return self._val

    def __repr__(self):
        return '[' + str(self._vars) + ' ' + str(self._vact) + ' ' + str(self._nact) + ' ' + str(self._val) + ']'


def unitClauses(f):
    return [c for c in f if 1 == c._nact and c._val is None]
        

def pureLiterals(f, m):
    pos = set()
    neg = set()
    for c in f:
        if c._val is not None:
            continue
        for v in c._vars:
            if c._vact[c._vars.index(v)]:
                if v > 0:
                    pos.add(v)
                else:
                    neg.add(v)
    pure = []
    for v in pos:
        if -v not in neg:
            if m[abs(v)] is None:
                pure.append(v)
    for v in neg:
        if -v not in pos:
            if m[abs(v)] is None:
                pure.append(v)
    return pure


def pickBranchingLiteral(m):
    l = [i for i in range(1, len(m)) if None == m[i]]
    return l[0] if len(l) else None
    # return random.choice(l) if l else None


def dpll(f, m):
    mc = [i for i in m]
    # Unit propagation
    changed = True
    while changed:
        changed = False
        units = unitClauses(f)
        for c in units:
            lit = c.getUnitVal()
            if lit is None:
                continue
            var = abs(lit)
            val = lit > 0
            if mc[var] is None:
                mc[var] = val
                changed = True
            elif mc[var] != val:
                return False, None
        for c in f:
            c.propagate(mc)

    # Pure literal elimination
    pure = pureLiterals(f, mc)
    for lit in pure:
        var = abs(lit)
        mc[var] = (lit > 0)
        for c in f:
            c.propagate(mc)
    
    # Check if all clauses are satisfied
    if all(c._val is True for c in f):
        return True, mc
    
    # Check if any clause is unsatisfied
    if any(c._val is False for c in f):
        return False, None
    
    # Branching
    var = pickBranchingLiteral(mc)
    if var is None:
        return False, None
    
    # Try True branch
    mc[var] = True
    for c in f:
        c.propagate(mc)
    sat, model = dpll(f, mc)
    if sat:
        return True, model
    
    # Try False branch
    mc[var] = False
    for c in f:
        c.propagate(mc)
    return dpll(f, mc)


def loadCNFFile(fn):
    numvars = 0
    numclauses = 0
    clauses = []
    with open(fn, 'r') as fs:
        for line in fs:
            if line[0] == '%': break
            # p is the description line
            if line[0] == 'p':
                numvars = int(line.split()[2])
                numclauses = int(line.split()[3])
                continue
            # c is a comment
            if line[0] == 'c': continue
            if numvars > 0:
                tmp = line.split()
                tmp = [int(tmp[i]) for i in range(len(tmp) - 1)]
                clauses.append(Clause(tmp))
                assert abs(tmp[0]) <= numvars and abs(tmp[1]) <= numvars and abs(tmp[2]) <= numvars
    assert len(clauses) == numclauses
    return numvars, clauses


if __name__ == '__main__':
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("-c", "--cnf", type=str, default="", help='<cnf file>')
    args = ap.parse_args()
    if args.cnf != "":
        print(f"CNF file  : {args.cnf}")
        numvars, clauses = loadCNFFile(args.cnf)
        m = [None for i in range(numvars + 1)]
        ret, m = (dpll(clauses, m))
        print([(i if m[i] == True else -i) for i in range(1, len(m))])