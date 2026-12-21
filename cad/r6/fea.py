"""Independent linear tetrahedra check of local thumb mount, N and mm."""

import gmsh as g, numpy as np, sys, json
from pathlib import Path
from skfem import MeshTet, Basis, ElementVector, ElementTetP1, asm, condense, solve
from skfem.models.elasticity import linear_elasticity, lame_parameters, linear_stress

out = Path(__file__).resolve().parent
g.initialize()
g.option.setNumber("General.Terminal", 0)
g.model.occ.importShapes(str(out.parent / "r5/thumb_base.step"))
g.model.occ.synchronize()
faces = [i for _, i in g.model.getEntities(2)]


def face(area, z):
    return min(
        faces,
        key=lambda i: (
            abs(g.model.occ.getMass(2, i) - area)
            + abs(g.model.occ.getCenterOfMass(2, i)[2] - z)
        ),
    )


regions = [face(217.972, -11.25), face(37.636, 5.1745), face(37.636, -5.1745)]
print([g.model.occ.getCenterOfMass(2, i) for i in regions], flush=True)
for h in [float(x) for x in sys.argv[1:]] or [1.3, 0.85, 0.62]:
    g.model.mesh.clear()
    g.option.setNumber("Mesh.MeshSizeMax", h)
    g.option.setNumber("Mesh.MeshSizeMin", 0.25)
    g.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
    g.model.mesh.generate(3)
    ids, xyz, _ = g.model.mesh.getNodes()
    remap = np.zeros(ids.max() + 1, dtype=int)
    remap[ids] = np.arange(len(ids))
    xyz = xyz.reshape(-1, 3)
    tet = remap[g.model.mesh.getElementsByType(4)[1]].reshape(-1, 4)
    m = MeshTet(xyz.T.copy(), tet.T.copy())
    basis = Basis(m, ElementVector(ElementTetP1()))
    mat = lame_parameters(1650, 0.39)
    K = asm(linear_elasticity(*mat), basis)
    F = np.zeros(basis.N)
    for j, i in enumerate(regions):
        tri = remap[g.model.mesh.getElementsByType(2, i)[1]].reshape(-1, 3)
        if j == 0:
            D = basis.nodal_dofs[:, np.unique(tri)].flatten()
            continue
        a, b, c = xyz[tri].transpose(1, 0, 2)
        areas = np.linalg.norm(np.cross(b - a, c - a), axis=1)
        np.add.at(F, basis.nodal_dofs[0, tri], 5 * areas[:, None] / areas.sum() / 3)
    U = solve(*condense(K, F, D=D))
    strain = basis.interpolate(U).grad[:, :, :, 0]
    stress = linear_stress(*mat)((strain + strain.swapaxes(0, 1)) / 2)
    dev = stress - np.eye(3)[:, :, None] * np.trace(stress, axis1=0, axis2=1) / 3
    vm = np.sqrt(1.5 * (dev**2).sum((0, 1)))
    r = dict(
        h=h,
        nodes=len(ids),
        elements=len(tet),
        load_N=float(sum(F)),
        reaction_N=float((K @ U - F).reshape(-1, 3)[:, 0][np.unique(D // 3)].sum()),
        max_mm=float(np.linalg.norm(U.reshape(-1, 3), axis=1).max()),
        peak_MPa=float(vm.max()),
        p99_MPa=float(np.percentile(vm, 99)),
    )
    print(r, flush=True)
    (out / f"fea-{h}.json").write_text(json.dumps(r, indent=2))
g.finalize()
