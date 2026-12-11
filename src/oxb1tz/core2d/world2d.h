#ifndef OXB_WORLD2D_H
#define OXB_WORLD2D_H

#include "oxb1tz/core2d.h"
#include "oxb1tz/queue.h"
#include "oxb1tz/core2d/pool2d.h"
#include "oxb1tz/core2d/contacthash2d.h"
#include "oxb1tz/core2d/bvh2d.h"
#include "oxb1tz/core2d/solver2d.h"
#include "oxb1tz/core2d/island2d.h"


struct oxb_world2d {
 oxb_allocator      _allocator;
 oxb_pool2d         _pool2d;
 oxb_contacthash2d  _contacts;
 oxb_bvh2d          _bvh2d;
 oxb_solver2d_input _input;
 oxb_island2d       _island;
 oxb_sensorhash2d   _sensor_events;
 
 oxb_vec2           _gravity;

 oxb_core2d_enqueue _worker_enqueue;
 oxb_core2d_isfinished _worker_finished;
 oxb_core2d_wait    _worker_wait;
 void               **_fences;
 uint8_t            _worker_count;

 float              _linear_rest_threshold;
 float              _angular_rest_threshold;
 float              _rest_time_threshold;
 float              _max_omega;
 
 /* active / non-active tracker */
 size_t             _dynamic_active_size;
 size_t             _dynamic_sleeping_size;
 bool               _trigger_partition;

 /* manifold partition */
 size_t             _manifold_partition[35];
 bool               _manifold_stale;

 uint8_t            _substeps;
 uint8_t            _island_frame;
};

oxb_world2d* oxb_world2d_create(const oxb_world2d_info *oxb_restrict const info);
void oxb_world2d_destroy(oxb_world2d *oxb_restrict const world);
oxb_pool2d* oxb_world2d_getpool2d(oxb_world2d *oxb_restrict const world);
oxb_handle oxb_world2d_querypoint(oxb_world2d *oxb_restrict const world, oxb_vec2 point);
void oxb_world2d_step(oxb_world2d *oxb_restrict const world, const float dt);

#endif
