"""Finite stair-side solids for SCAN, derived once from the original map returns."""
import hashlib
import json

import numpy as np


FITTED_SIDE = 'static_regular_wall_strip_from_retained_side_fit'


def _original_rows(model):
    """Resolve the mapping retained by the map producer for wall records only."""
    rows = {}
    for surface in model.surfaces:
        source = surface.get('source', {})
        if source.get('original_structure_xyz_unchanged') is not True:
            continue
        planning = source['planning_record_indices']
        original = source['original_structure_indices']
        if len(planning) != len(original):
            raise ValueError('stair_structure_lineage_size_mismatch')
        for index, row in zip(planning, original):
            if rows.setdefault(index, row) != row:
                raise ValueError('ambiguous_stair_structure_lineage')
    return rows


def _ends(box):
    half_x = box['_half'][0]
    axis = box['_rotation'][:2, 0]
    return box['_center'][:2] + np.array([[-half_x], [half_x]]) * axis


def measured_stair_boundaries(model, model_hash, original_xyz, resolution):
    """Turn fitted cost strips into hard collision bounds without inventing end caps.

    Keep adjacent measured wall sections joined. Each half uses its own heights
    and shares near-seam samples with its neighbour. At exposed ends use the
    actual longitudinal extent of the returns, with half a map cell of tolerance.
    Lateral width remains the fitted wall's full width. Other solids are literal.
    """
    boxes = model.obstacles
    fitted = [b for b in boxes if isinstance(b['source'], dict) and b['source'].get('kind') == FITTED_SIDE
              and b['source'].get('not_literal_solid_geometry') is True]
    rows = _original_rows(model) if fitted else {}
    if not rows:
        # Older packages have no identity-preserving wall record mapping.
        return boxes, model_hash
    margin = float(resolution) / 2
    if not np.isfinite(margin) or margin <= 0:
        raise ValueError('invalid_stair_boundary_resolution')
    measured = {}
    for b in fitted:
        source = b['source']
        indices = source['planning_record_indices']
        if source['planning_map_sha256'] != model.record['planning_map_sha256']:
            raise ValueError('stair_boundary_source_mismatch')
        if not indices or any(i not in rows for i in indices):
            # A legacy strip with incomplete lineage keeps its original solid.
            continue
        indices = np.asarray([rows[i] for i in indices])
        if indices.dtype.kind not in 'iu' or indices.min() < 0 or indices.max() >= len(original_xyz):
            raise ValueError('stair_boundary_source_index_invalid')
        xyz = original_xyz[indices]
        if not np.isfinite(xyz).all():
            raise ValueError('invalid_stair_boundary_samples')
        measured[b['structure_id']] = xyz

    if not measured:
        return boxes, model_hash

    # Find shared faces in map XY. Both sides of a seam borrow heights from
    # the closest measured neighbourhood on the other side. A nearby parallel
    # wall or the flight above cannot create a spurious attachment.
    ends = {b['structure_id']: _ends(b) for b in fitted}
    joints = {}
    for b in fitted:
        for other in fitted:
            if b is other or not np.allclose(b['_rotation'], other['_rotation'], atol=1e-8, rtol=0):
                continue
            if abs(b['_center'][2] - other['_center'][2]) > b['_half'][2] + other['_half'][2] + 2*margin:
                continue
            for end in range(2):
                if np.linalg.norm(ends[b['structure_id']][end] - ends[other['structure_id']][1-end]) < 1e-5:
                    joints[b['structure_id'], end] = other['structure_id']

    result = []
    split_budget = 256 - len(boxes)  # unchanged SupportReference wire contract
    for b in boxes:
        sid = b['structure_id']
        if sid not in measured:
            result.append(b)
            continue
        rot, center, half = b['_rotation'], b['_center'], b['_half']
        local = (measured[sid] - center) @ rot
        x = local[:, 0]
        lo, hi = max(-half[0], x.min()-margin), min(half[0], x.max()+margin)
        if hi <= lo:
            result.append(b)
            continue
        context = [local]
        for end in range(2):
            neighbour = joints.get((sid, end))
            if neighbour is None:
                continue
            if neighbour not in measured:
                seam_x = half[0] if end else -half[0]
                context.append(np.array([[seam_x, 0., -half[2]], [seam_x, 0., half[2]]]))
                if end:
                    hi = half[0]
                else:
                    lo = -half[0]
                continue
            near = (measured[neighbour]-center) @ rot
            nearest = np.min(near[:, 0]) if end else np.max(near[:, 0])
            context.append(near[np.abs(near[:, 0]-nearest) <= 2*margin])
            if end:
                hi = half[0]
            else:
                lo = -half[0]
        mid = (lo + hi) / 2
        edges = [lo, hi]
        if split_budget > 0 and x.min() < mid < x.max():
            edges = [lo, mid, hi]
            split_budget -= 1
        context = np.concatenate(context)
        for i, (left, right) in enumerate(zip(edges, edges[1:])):
            # Include the measured neighbours at both ends of the span. This
            # gives adjacent pieces overlapping Z ranges even on sloped rails.
            x_all = context[:, 0]
            below = x_all[x_all < left]
            above = x_all[x_all > right]
            near = context[(x_all >= (below.max()-2*margin if len(below) else left-2*margin)) &
                           (x_all <= (above.min()+2*margin if len(above) else right+2*margin))]
            if len(near):
                zlo = max(-half[2], near[:, 2].min()-margin)
                zhi = min(half[2], near[:, 2].max()+margin)
            else:
                zlo, zhi = -half[2], half[2]
            if zhi <= zlo:
                zlo, zhi = -half[2], half[2]
            midpoint = center + rot @ np.array([(left+right)/2, 0., (zlo+zhi)/2])
            result.append(dict(structure_id=f'{sid}_span{i}',
                pose=dict(position=midpoint.tolist(), orientation_xyzw=b['pose']['orientation_xyzw']),
                half_extents_xyz=[(right-left)/2, float(half[1]), (zhi-zlo)/2],
                source=dict(kind='measured_stair_side_span', parent_structure_id=sid)))
    geometry = [[b['structure_id'], b['pose'], b['half_extents_xyz']] for b in result]
    digest = hashlib.sha256(json.dumps([model_hash, geometry], sort_keys=True,
                            separators=(',', ':'), allow_nan=False).encode()).hexdigest()
    return result, digest
