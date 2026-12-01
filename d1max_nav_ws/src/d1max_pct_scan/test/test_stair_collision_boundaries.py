"""The local hard wall must end at measured returns and remain continuous across strips."""
import numpy as np
import pytest

from d1max_pct_planner.stair_model_geometry import ParametricStairModel
from d1max_pct_scan.stair_collision_boundaries import FITTED_SIDE, measured_stair_boundaries
from test_parametric_stair_reference import model_record


def fixture():
    r = model_record()
    cloud = []
    boxes = []
    for i, x_values in enumerate((np.linspace(.28, .99, 12), np.linspace(1.03, 1.9, 15))):
        first = len(cloud)
        for x in x_values:
            for height in (x * .5 + .1, x * .5 + .45):
                cloud.append([x, .65, height])
        boxes.append(dict(structure_id=f'wall_{i}',
            pose=dict(position=[i+.5, .65, i*.5+.5], orientation_xyzw=[0.,0.,0.,1.]),
            half_extents_xyz=[.500001, .04, .5],
            source=dict(kind=FITTED_SIDE, planning_map_sha256=r['planning_map_sha256'],
                        not_literal_solid_geometry=True,
                        planning_record_indices=list(range(first, len(cloud))))))
    boxes.append(r['obstacles'][0])
    r['obstacles'] = boxes
    # Deliberately make original indices differ from the planning PCD order.
    r['surfaces'][0]['source'] = dict(original_structure_xyz_unchanged=True,
        planning_record_indices=list(range(len(cloud))),
        original_structure_indices=list(reversed(range(len(cloud)))))
    return r, np.asarray(cloud[::-1])


def contains(box, pt):
    return np.all(abs(np.asarray(pt)-box['pose']['position']) <= np.array(box['half_extents_xyz'])+1e-8)


def test_local_wall_does_not_extrapolate_at_portal_or_open_a_gap_on_the_flight():
    record, xyz = fixture()
    model = ParametricStairModel(record)
    bounds, identity = measured_stair_boundaries(model, 'b'*64, xyz, .1)
    walls = bounds[:-1]
    assert len(walls) == 4 and bounds[-1] is model.obstacles[-1]
    assert identity != 'b'*64 and len(identity) == 64
    assert measured_stair_boundaries(model, 'b'*64, xyz, .1)[1] == identity
    for pt in xyz:
        assert any(contains(b, pt) for b in walls)
    # Both within-strip and between-strip seams remain closed in 3D.
    for x in np.linspace(.28, 1.9, 401):
        assert any(contains(b, [x, .65, x*.5+.2]) for b in walls)
    # A short approach to the physical wall must stay available in both directions.
    assert contains(model.obstacles[0], [.15, .65, .35])
    assert not any(contains(b, [.15, .65, .35]) for b in walls)
    assert not any(contains(b, [1.99, .65, 1.15]) for b in walls)
    assert not any(contains(b, [.29, .65, .96]) for b in walls)
    assert record['obstacles'][0]['half_extents_xyz'] == [.500001,.04,.5]


def test_legacy_map_and_invalid_lineage():
    record, xyz = fixture()
    record['surfaces'][0]['source'] = {}
    model = ParametricStairModel(record)
    boxes, identity = measured_stair_boundaries(model, 'b'*64, xyz, .1)
    assert boxes is model.obstacles and identity == 'b'*64
    record, xyz = fixture()
    record['obstacles'][0]['source']['planning_record_indices'][0] = len(xyz)
    model = ParametricStairModel(record)
    boxes, _ = measured_stair_boundaries(model, 'b'*64, xyz, .1)
    assert boxes[0] is model.obstacles[0]
    record['obstacles'][1]['source']['planning_map_sha256'] = 'f'*64
    with pytest.raises(ValueError, match='source_mismatch'):
        measured_stair_boundaries(ParametricStairModel(record), 'b'*64, xyz, .1)
