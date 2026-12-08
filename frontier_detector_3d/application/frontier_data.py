"""Versioned, JSON-compatible frontier snapshots for external consumers.

No ROS imports: AVCE may consume this dictionary directly or its ROS JSON form.
All geometry in one record belongs to one source map pair. IDs are local to it.
"""


def build_frontier_data(report, frame_id, session_id, sequence, published_stamp_ns,
                        include_voxels=True):
    source, result = report.source, report.result
    valid = source.valid
    clusters = []
    if valid:
        for rank, cluster in enumerate(result.top_k_by_gain(len(result.clusters)), 1):
            coordinates = [(v.coord.i, v.coord.j, v.coord.k) for v in cluster.voxels]
            lower = [result.map_origin[a] + min(c[a] for c in coordinates) * result.map_resolution
                     for a in range(3)]
            upper = [result.map_origin[a] + (max(c[a] for c in coordinates) + 1) * result.map_resolution
                     for a in range(3)]
            record = {
                "id": cluster.id,
                "rank": rank,
                "voxel_count": cluster.size,
                "centroid_m": list(cluster.centroid_world),
                "representative_m": list(cluster.goal_world),
                "bounds_m": {"min": lower, "max": upper},
                "exposed_face_count": cluster.information_gain,
                "surface_area_m2": cluster.information_gain * result.map_resolution**2,
            }
            if include_voxels:
                record["voxels"] = sorted(
                    [[v.coord.i, v.coord.j, v.coord.k, v.unknown_face_mask]
                     for v in cluster.voxels])
            clusters.append(record)
    retained = sum(c["voxel_count"] for c in clusters)
    return {
        "schema_version": 1,
        "session_id": session_id,
        "sequence": sequence,
        "frame_id": frame_id,
        "published_stamp_ns": published_stamp_ns,
        "source_stamps_ns": {"occupied": source.occupied_stamp_ns, "free": source.free_stamp_ns},
        "map_valid": valid,
        "status": source.state,
        "reason": source.reason,
        "resolution_m": result.map_resolution if valid else None,
        "origin_m": list(result.map_origin) if valid else None,
        "known_voxel_count": len(source.grid) if valid else None,
        "total_frontier_voxels": result.total_frontier_voxels if valid else None,
        "retained_frontier_voxels": retained if valid else None,
        "filtered_frontier_voxels": result.total_frontier_voxels - retained if valid else None,
        "voxel_geometry_included": include_voxels,
        "clusters": clusters,
    }
