import sys; sys.path.insert(0,'.')
from ik_chess import piece_sets as ps
from ik_chess.scene import build
for n in ps.SPECS:
    spec=ps.SPECS[n]
    print(n, {L: round(ps.piece_mass_kg(spec,L)*1e3,1) for L in 'KQRBNP'}, 'total', round(sum(ps.COUNTS[L]*ps.piece_mass_kg(spec,L) for L in 'KQRBNP')*1e3))
L=ps.layout_for_set(sys.argv[1] if len(sys.argv)>1 else 'fide_c02')
m,meta=build(L,arm='long')
print('built', m.ngeom, m.nmesh, L.square, L.piece_scale, L.center)
