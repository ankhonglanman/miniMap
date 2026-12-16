#ifndef NAV_FFI_H
#define NAV_FFI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct NavEngineHandle NavEngineHandle;
typedef struct NavSessionHandle NavSessionHandle;

/* Load compiled .navbin graph from filesystem or raw memory buffer. */
NavEngineHandle *nav_engine_load_file(const char *path_utf8);
NavEngineHandle *nav_engine_load_bytes(const uint8_t *data, size_t len);
void nav_engine_free(NavEngineHandle *handle);

/* Search POIs using Vietnamese accent-insensitive query; returns JSON string. */
char *nav_engine_search_pois_json(const NavEngineHandle *handle, const char *query_utf8, uint32_t limit);

/* Route between two POI IDs.
 * weight_code: 0 = road_distance_m, 1 = road_duration_s, 2 = haversine_m
 * algo_code:   0 = dijkstra, 1 = astar, 2 = bidirectional_astar
 */
char *nav_engine_route_pois_json(
    const NavEngineHandle *handle,
    const char *start_poi_utf8,
    const char *goal_poi_utf8,
    int32_t weight_code,
    int32_t algo_code
);

/* Realtime GPS navigation session API. */
NavSessionHandle *nav_session_create(
    const NavEngineHandle *handle,
    const char *goal_poi_utf8,
    int32_t weight_code
);

char *nav_session_push_gps_json(
    NavSessionHandle *session,
    double lat,
    double lon,
    float accuracy_m,
    float speed_mps,
    float bearing_deg,
    int64_t timestamp_ms
);

char *nav_session_get_route_geojson(const NavSessionHandle *session);
void nav_session_free(NavSessionHandle *session);

/* Must be called to release every non-NULL JSON string returned by this library. */
void nav_string_free(char *ptr);

/* Interactive graph editor + shortest-path & max-flow demo C-ABI. */
typedef struct DemoGraphHandle DemoGraphHandle;

DemoGraphHandle *demo_graph_new(void);
void demo_graph_free(DemoGraphHandle *handle);
void demo_graph_clear(DemoGraphHandle *handle);

uint32_t demo_graph_add_vertex(DemoGraphHandle *handle, const char *label_utf8, double x, double y);
int32_t demo_graph_move_vertex(DemoGraphHandle *handle, uint32_t vertex_id, double x, double y);
int32_t demo_graph_rename_vertex(DemoGraphHandle *handle, uint32_t vertex_id, const char *label_utf8);
int32_t demo_graph_remove_vertex(DemoGraphHandle *handle, uint32_t vertex_id);

uint32_t demo_graph_add_edge(
    DemoGraphHandle *handle,
    uint32_t u,
    uint32_t v,
    int64_t weight,
    int64_t capacity,
    int32_t directed
);
int32_t demo_graph_update_edge(
    DemoGraphHandle *handle,
    uint32_t edge_id,
    int64_t weight,
    int64_t capacity,
    int32_t directed
);
int32_t demo_graph_reverse_edge(DemoGraphHandle *handle, uint32_t edge_id);
int32_t demo_graph_remove_edge(DemoGraphHandle *handle, uint32_t edge_id);

/* algo_code:
 *   Shortest Path: 0 = Dijkstra, 1 = A*, 2 = Bidirectional A*, 3 = Bellman-Ford, 4 = BFS (Min Hops)
 *   Max Flow:      10 = Edmonds-Karp, 11 = Dinic, 12 = Ford-Fulkerson DFS
 */
char *demo_graph_run_algorithm_json(
    const DemoGraphHandle *handle,
    int32_t algo_code,
    uint32_t source_id,
    uint32_t target_id
);

/* category_code: 0 = Shortest Path (all 5), 1 = Max Flow (all 3) */
char *demo_graph_compare_json(
    const DemoGraphHandle *handle,
    int32_t category_code,
    uint32_t source_id,
    uint32_t target_id
);

#ifdef __cplusplus
}
#endif

#endif /* NAV_FFI_H */
