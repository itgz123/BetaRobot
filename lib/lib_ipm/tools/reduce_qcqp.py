#!/usr/bin/env python3
"""Offline affine elimination for small quadratic models. See ../README.md."""
import argparse
import json
from fractions import Fraction as Q
from math import isqrt
from pathlib import Path


def add(dst, term, value):
    dst[term] = dst.get(term, 0) + value
    if not dst[term]:
        del dst[term]


def parse(poly, variables, degree=2):
    result = {}
    for key, value in poly.items():
        term = () if key == '1' else tuple(sorted(key.split('*')))
        if len(term) > degree or not set(term) <= variables:
            raise ValueError(f'invalid monomial: {key}')
        add(result, term, Q(str(value)))
    return result


def substitute(poly, name, expr):
    """Substitute one affine expression, including both factors of a square."""
    result = {}
    for term, coef in poly.items():
        parts = {(): coef}
        for var in term:
            factor = expr if var == name else {(var,): 1}
            product = {}
            for left, a in parts.items():
                for right, b in factor.items():
                    add(product, tuple(sorted(left + right)), a * b)
            parts = product
        for key, value in parts.items():
            add(result, key, value)
    return result


def solve_for(row, name):
    return {key: -value / row[name,] for key, value in row.items() if key != (name,)}


def independent(rows):
    # Preserve original rows for numerical scaling. Only the rank test uses elimination.
    basis = {}
    for original in rows:
        row = original
        for name, expr in basis.items():
            row = substitute(row, name, expr)
        pivot = next((key[0] for key in row if key), None)
        if pivot is not None:
            basis[pivot] = solve_for(row, pivot)
            yield original
        elif row:
            raise ValueError('inconsistent equalities')


def tighten(rows):
    # Only split a*x^2 <= b if the endpoints are exactly rational.
    bounds = {}
    for row in rows:
        terms = [key for key in row if key]
        rhs = -row.get((), 0)
        if not terms:
            if rhs < 0:
                raise ValueError('infeasible constant inequality')
            continue
        if len(terms) == 1 and len(set(terms[0])) == 1:
            key = terms[0]
            coef = row[key]
            if len(key) == 1:
                sign = 1 if coef > 0 else -1
                endpoints = [(sign, rhs / abs(coef))]
            elif coef > 0:
                square = rhs / coef
                if square < 0:
                    raise ValueError('negative upper bound on a square')
                root = Q(isqrt(square.numerator), isqrt(square.denominator))
                if root * root != square:
                    yield row
                    continue
                endpoints = [(1, root), (-1, root)]
            else:
                yield row
                continue
            for sign, end in endpoints:
                index = (key[0], sign)
                bounds[index] = min(end, bounds.get(index, end))
        else:
            yield row
    for (name, sign), end in bounds.items():
        if end + bounds.get((name, -sign), -end) < 0:
            raise ValueError(f'empty interval: {name}')
        yield {(name,): sign, (): -end}


def encode(poly):
    return {'*'.join(key) or '1': str(value) for key, value in poly.items() if value}


def reduce_model(data):
    variables = list(data['variables'])
    names = set(variables)
    if len(names) != len(variables) or not all(x.isidentifier() for x in names):
        raise ValueError('expected unique variable names')
    eq = [parse(p, names, 1) for p in data.get('eq', [])]
    le = [parse(p, names) for p in data.get('le', [])]
    obj = parse(data['objective'], names)
    recovery = {}
    for name in data['eliminate']:
        pivot = min((row for row in eq if (name,) in row), key=len, default=None)
        if pivot is None:
            raise ValueError(f'no equality pivot for {name}')
        eq.remove(pivot)
        variables.remove(name)
        expr = solve_for(pivot, name)
        eq = [substitute(row, name, expr) for row in eq]
        le = [substitute(row, name, expr) for row in le]
        obj = substitute(obj, name, expr)
        recovery = {k: substitute(v, name, expr) for k, v in recovery.items()}
        recovery[name] = expr
    return dict(variables=variables, objective=encode(obj),
                eq=[encode(row) for row in independent(eq)],
                le=[encode(row) for row in tighten(le)],
                recover={k: encode(v) for k, v in recovery.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    args = parser.parse_args()
    try:
        data = json.loads(args.model.read_text(encoding='utf-8'), parse_float=str)
        print(json.dumps(reduce_model(data), indent=2, ensure_ascii=False))
    except (ValueError, KeyError, TypeError, ZeroDivisionError, OSError) as error:
        parser.error(str(error))
