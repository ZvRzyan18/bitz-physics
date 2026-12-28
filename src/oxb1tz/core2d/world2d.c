#include "oxb1tz/core2d/world2d.h"
#include "oxb1tz/memory.h"




/**********************************************
*                single thread
**********************************************/

static size_t get_manifold_bucket(oxb_contacthash2d_node *oxb_restrict const node, oxb_world2d *oxb_restrict const world) {
 if((node->_manifold._flags & OXB_MANIFOLD2D_QUERIED) == 0) {
  world->_manifold_stale = true;
  return 34;
 }
 if(oxb_solver2d_contact_sleeping(&node->_manifold, &world->_input))
  return 33;
 if(node->_manifold._flags & OXB_MANIFOLD2D_SOLO)
  return 32;
 return node->_manifold._flags & OXB_MANIFOLD2D_COLOR;
}


static void manifold_partition(oxb_world2d *oxb_restrict const world) {
 size_t next[35];
 size_t start[35];

 oxb_contacthash2d_node *nodes = (oxb_contacthash2d_node*)world->_contacts._pool._bytes;

 size_t n = world->_contacts._pool._size;
 
 /*
  if i use pre counted that would cause an invalideted bug
  like if the manifold is flagged as sleeping and then the same island member accidentally 
  wakes up, then the previous sleeping manifold contains invalidated flag.
  
  no choice. it has to be counted linearly here.
 */
 oxb_memory_set(world->_manifold_partition, 0, sizeof(size_t) * 35);
 {
 	size_t i = 0;
 	for(; (i + 16) <= n; i += 16) {
 	 size_t id0 = get_manifold_bucket(&nodes[i + 0], world);
 	 size_t id1 = get_manifold_bucket(&nodes[i + 1], world);
 	 size_t id2 = get_manifold_bucket(&nodes[i + 2], world);
 	 size_t id3 = get_manifold_bucket(&nodes[i + 3], world);

 	 size_t id4 = get_manifold_bucket(&nodes[i + 4], world);
 	 size_t id5 = get_manifold_bucket(&nodes[i + 5], world);
 	 size_t id6 = get_manifold_bucket(&nodes[i + 6], world);
 	 size_t id7 = get_manifold_bucket(&nodes[i + 7], world);

 	 size_t id8 = get_manifold_bucket(&nodes[i + 8], world);
 	 size_t id9 = get_manifold_bucket(&nodes[i + 9], world);
 	 size_t id10 = get_manifold_bucket(&nodes[i + 10], world);
 	 size_t id11 = get_manifold_bucket(&nodes[i + 11], world);
 	 
 	 size_t id12 = get_manifold_bucket(&nodes[i + 12], world);
 	 size_t id13 = get_manifold_bucket(&nodes[i + 13], world);
 	 size_t id14 = get_manifold_bucket(&nodes[i + 14], world);
 	 size_t id15 = get_manifold_bucket(&nodes[i + 15], world);

 	 oxb_compiler_memory_barrier();
 	 
   world->_manifold_partition[id0]++;
   world->_manifold_partition[id1]++;
   world->_manifold_partition[id2]++;
   world->_manifold_partition[id3]++;

   world->_manifold_partition[id4]++;
   world->_manifold_partition[id5]++;
   world->_manifold_partition[id6]++;
   world->_manifold_partition[id7]++;

   world->_manifold_partition[id8]++;
   world->_manifold_partition[id9]++;
   world->_manifold_partition[id10]++;
   world->_manifold_partition[id11]++;

   world->_manifold_partition[id12]++;
   world->_manifold_partition[id13]++;
   world->_manifold_partition[id14]++;
   world->_manifold_partition[id15]++;
 	}
  for(; i < n; i++) {
   world->_manifold_partition[get_manifold_bucket(&nodes[i], world)]++;
  }
 }


 size_t offset = 0;

 for(size_t i = 0; i < 35; i++) {
  start[i] = offset;
  next[i] = offset;
  offset += world->_manifold_partition[i];
 }

 for(size_t b = 0; b < 35; b++) {
  size_t end = start[b] + world->_manifold_partition[b];
  while(next[b] < end) {
   size_t actual = get_manifold_bucket(&nodes[next[b]], world);
   if(actual == b) {
    next[b]++;
   } else {
    oxb_container_swapindex(&world->_contacts._pool, next[b], next[actual]);
    next[actual]++;
   }
  }
 }
}


void active_dynamic_partition(oxb_world2d *world) {
 oxb_container *container = &world->_pool2d._containers[OXB_POOL2D_TYPE_DYNAMIC_2D];

 oxb_dynamic2d *arr = (oxb_dynamic2d*)container->_bytes;
 size_t n = container->_size;

 size_t left = 0;
 size_t right = n;

 while(left < right) {
  if(!(arr[left]._flags & OXB_FLAG_SLEEP_2D)) {
   left++;
  } else if (arr[right - 1]._flags & OXB_FLAG_SLEEP_2D) {
   right--;
  } else {
   oxb_container_swapindex(container, left, right - 1);
   left++;
   right--;
  }
 }
 world->_dynamic_active_size = left;
 world->_dynamic_sleeping_size = right;
}


oxb_noinline static void broadphase_query(oxb_handle ha, oxb_handle hb, void *w) {
 oxb_world2d *world = (oxb_world2d*)w;
 
 /* skip : static vs static */
 const bool a_static = ha._type == OXB_POOL2D_TYPE_STATIC_2D;
 const bool b_static = hb._type == OXB_POOL2D_TYPE_STATIC_2D;
 const bool a_sensor = ha._type == OXB_POOL2D_TYPE_SENSOR_2D;
 const bool b_sensor = hb._type == OXB_POOL2D_TYPE_SENSOR_2D;

 if(a_static && b_static)
  return;
  
 if(a_sensor || b_sensor) {
  if(a_sensor && b_sensor)
   return;
   
  oxb_collider2d a, b;
  oxb_pool2d_collider(&world->_pool2d, &a, ha);
  oxb_pool2d_collider(&world->_pool2d, &b, hb);
  /* early rejection */
  if((a._aabb._max._arr[0] < b._aabb._min._arr[0] || a._aabb._min._arr[0] > b._aabb._max._arr[0] || a._aabb._max._arr[1] < b._aabb._min._arr[1] || a._aabb._min._arr[1] > b._aabb._max._arr[1]))
   return;

  oxb_sensorhash2d_node *node = oxb_sensorhash2d_get(&world->_sensor_events, ha, hb);
  
  if(node != NULL) {
   if(node->_event._queried) 
    return;
  }
  oxb_manifold2d m;
  oxb_memory_set(&m, 0x00, sizeof(oxb_manifold2d));

  bool result = oxb_manifold2d_object_vs_object[a._flags][b._flags](&m, &a, &b);
  if(!result)
   return;
  
  if(node == NULL) {
   node->_event._queried = true;
   node->_event._a = ha;
   node->_event._b = hb;
  } else {
   oxb_sensorevent2d sensor_event;
   sensor_event._queried = true;
   sensor_event._a = ha;
   sensor_event._b = hb;
   oxb_sensorhash2d_insert(&world->_sensor_events, &sensor_event);
  }

 } else { /* non sensor */

  oxb_collider2d a, b;
  oxb_pool2d_collider(&world->_pool2d, &a, ha);
  oxb_pool2d_collider(&world->_pool2d, &b, hb);
  /* early rejection */
 if((a._aabb._max._arr[0] < b._aabb._min._arr[0] || a._aabb._min._arr[0] > b._aabb._max._arr[0] || a._aabb._max._arr[1] < b._aabb._min._arr[1] || a._aabb._min._arr[1] > b._aabb._max._arr[1]))
   return;

 
  oxb_contacthash2d_node *node = oxb_contacthash2d_get(&world->_contacts, ha, hb);
 
  /* skip duplicates */
  if(node != NULL) {
   if(node->_manifold._flags & OXB_MANIFOLD2D_QUERIED) {
    return;
   }
  }


  bool reset_frame = world->_island_frame == 0;
  bool both_dynamic = ha._type == hb._type && ha._type == OXB_POOL2D_TYPE_DYNAMIC_2D;

  oxb_dynamic2d *obj_a = NULL;
  oxb_dynamic2d *obj_b = NULL;

  if(both_dynamic) {
   obj_a = (oxb_dynamic2d*)oxb_pool2d_get(&world->_pool2d, ha);
   obj_b = (oxb_dynamic2d*)oxb_pool2d_get(&world->_pool2d, hb);
   if((obj_a->_flags & OXB_FLAG_SLEEP_2D) && (obj_b->_flags & OXB_FLAG_SLEEP_2D) && !reset_frame && node != NULL) {
    oxb_pool_id a_island_id = oxb_island2d_find(&world->_island, obj_a->_island_id);
    oxb_pool_id b_island_id = oxb_island2d_find(&world->_island, obj_b->_island_id);
  
    bool is_equal_island = oxb_pool_id_isequal(a_island_id, b_island_id);

    if(is_equal_island && oxb_island2d_sleeping(&world->_island, a_island_id)) {
     node->_manifold._flags |= OXB_MANIFOLD2D_QUERIED;
     oxb_solver2d_contact_prepare(&node->_manifold, &world->_input);
     return;
    }
   }
  } else if(node != NULL) {
 	 if(oxb_solver2d_contact_sleeping(&node->_manifold, &world->_input)) {
    node->_manifold._flags |= OXB_MANIFOLD2D_QUERIED;
    oxb_solver2d_contact_prepare(&node->_manifold, &world->_input);
    return;
  	}
  }
 
  /* narrowphase */
  oxb_manifold2d m;
  oxb_memory_set(&m, 0x00, sizeof(oxb_manifold2d));

  bool result = oxb_manifold2d_object_vs_object[a._flags][b._flags](&m, &a, &b);
  if(!result)
   return;


  /* DSU merging */
  if(both_dynamic) {
   bool resting_a = (obj_a->_flags & OXB_FLAG_REST_2D) != 0;
   bool resting_b = (obj_b->_flags & OXB_FLAG_REST_2D) != 0;
   if(oxb_pool_id_isnull(obj_a->_island_id)) {
    obj_a->_island_id = oxb_island2d_acquire(&world->_island, resting_a, obj_a->_allocation);
   }
   if(oxb_pool_id_isnull(obj_b->_island_id)) {
    obj_b->_island_id = oxb_island2d_acquire(&world->_island, resting_b, obj_b->_allocation);
   }
   oxb_island2d_merge(&world->_island, obj_a->_island_id, obj_b->_island_id);
   oxb_container_id group_id = oxb_island2d_groupid(&world->_island, obj_a->_island_id);
   oxb_island2d_group *group = oxb_container_get(&world->_island._group_container, group_id);
   group->_sleeping &= resting_a;
   group->_sleeping &= resting_b;

   oxb_dynamic2d_updatesleep(obj_a, world);
   oxb_dynamic2d_updatesleep(obj_b, world);
  } else {
   if(ha._type == OXB_POOL2D_TYPE_DYNAMIC_2D) {
    obj_a = (oxb_dynamic2d*)oxb_pool2d_get(&world->_pool2d, ha);
    oxb_dynamic2d_updatesleep(obj_a, world);
   }
   if(hb._type == OXB_POOL2D_TYPE_DYNAMIC_2D) {
    obj_b = (oxb_dynamic2d*)oxb_pool2d_get(&world->_pool2d, hb);
    oxb_dynamic2d_updatesleep(obj_b, world);
   }
  }
 
 
 
  if(node == NULL) {
   m._flags |= OXB_MANIFOLD2D_QUERIED;
   oxb_solver2d_contact_prepare(&m, &world->_input);
   oxb_contacthash2d_insert(&world->_contacts, &m);
  } else {
   node->_manifold._flags |= OXB_MANIFOLD2D_QUERIED;
   oxb_manifold2d_combine(&node->_manifold, &m);
   oxb_solver2d_contact_prepare(&node->_manifold, &world->_input);
  }
 
 } /*non-sensor*/

}


oxb_noinline static void single_thread_pipeline(oxb_world2d *oxb_restrict const world, const float dt) {
 float divided_dt = dt / (float)world->_substeps;

 float damping_ratio = 2.6f;
 float hertz = 9.33f;

 float soft_dt = dt;
 float omega = hertz * 6.28318530f;
  
	const float a1 = 2.0f * damping_ratio + omega * soft_dt;
	const float a2 = soft_dt * omega * a1;
	const float a3 = 1.0f / (1.0f + a2);
	world->_input._bias_coeff = omega / a1;
	world->_input._mass_coeff = a2 * a3;
	world->_input._impulse_coeff = a3;
	world->_input._dt = soft_dt;
	world->_input._inv_dt = 1.0f / soft_dt;
	world->_input._ctx = (void*)world;


 
 /* collision broadphase */
 if(oxb_bvh2d_shouldrebuild(&world->_bvh2d, 5)) 
  oxb_bvh2d_mediansplit(&world->_bvh2d, &world->_pool2d);


 oxb_bvh2d_traversepairs(&world->_bvh2d, broadphase_query, world);



 bool reset_frame = world->_island_frame == 0;
 if(reset_frame) {
  oxb_island2d_reset(&world->_island);
 }
 
 
 /* manifold color + active state partition */
 manifold_partition(world);
 if(!reset_frame) {
 if(world->_manifold_stale) {
  oxb_contacthash2d_node *node = ((oxb_contacthash2d_node*)world->_contacts._pool._bytes) + (world->_contacts._pool._size - 1);
  if((node->_manifold._flags & OXB_MANIFOLD2D_QUERIED) == 0)
   oxb_contacthash2d_remove(&world->_contacts, node);
  world->_manifold_stale = false;
 }
 }



 /* reset sensor event state, and remove stale */
 for(size_t i = 0; i < world->_sensor_events._pool._size;) {
  oxb_sensorhash2d_node *node = ((oxb_sensorhash2d_node*)world->_sensor_events._pool._bytes) + i;
  if(node->_event._queried) {
   node->_event._queried = false;
   i++;
  } else {
   oxb_sensorhash2d_remove(&world->_sensor_events, node);
  }
 }

 
 {/* solver*/
 for(size_t i = 0; i < world->_pool2d._containers[OXB_POOL2D_TYPE_JOINT_2D]._size; i++) {
  oxb_joint2d *joint = ((oxb_joint2d*)world->_pool2d._containers[OXB_POOL2D_TYPE_JOINT_2D]._bytes) + i;
  oxb_joint2d_presolve(joint, &world->_input);
 }
 for(size_t i = 0; i < world->_pool2d._containers[OXB_POOL2D_TYPE_JOINT_2D]._size; i++) {
  oxb_joint2d *joint = ((oxb_joint2d*)world->_pool2d._containers[OXB_POOL2D_TYPE_JOINT_2D]._bytes) + i;
  oxb_joint2d_solve(joint, &world->_input);
 }



 if(!reset_frame) {
 size_t current_offset = 0;
 for(size_t i = 0; i < 32; i++) {
  size_t current_size = world->_manifold_partition[i];
  if(current_size > 0)
   oxb_solver2d_contact_presolve_iterate(world->_contacts._pool._bytes, current_offset, current_offset + current_size, &world->_input);
  current_offset += current_size;
 }
 {
  size_t current_size = world->_manifold_partition[32];
  if(current_size > 0)
   oxb_solver2d_contact_presolve_iterate(world->_contacts._pool._bytes, current_offset, current_offset + current_size, &world->_input);
 }
 }


 /* parallel solver */
 if(!reset_frame) {
 size_t current_offset = 0;
 for(size_t i = 0; i < 32; i++) {
  size_t current_size = world->_manifold_partition[i];
  if(current_size > 0)
   oxb_solver2d_contact_solve_iterate(world->_contacts._pool._bytes, current_offset, current_offset + current_size, &world->_input);
  current_offset += current_size;
 }
 {
  size_t current_size = world->_manifold_partition[32];
  if(current_size > 0)
   oxb_solver2d_contact_solve_iterate_solo(world->_contacts._pool._bytes, current_offset, current_offset + current_size, &world->_input);
 }
 }


 if(reset_frame) {
  /* resets the island value value */
  size_t i = 0;
  oxb_container *dynamic_container = &world->_pool2d._containers[OXB_POOL2D_TYPE_DYNAMIC_2D];
  size_t dynamic_len = world->_dynamic_active_size;
  
  /* process active with integrate */
  for(; (i+4) <= dynamic_len; i+=4) {
   oxb_dynamic2d *dynamic_body = ((oxb_dynamic2d*)dynamic_container->_bytes) + i;
/*
   oxb_dynamic2d_updaterest(&dynamic_body[0], world, dt);
   oxb_dynamic2d_updaterest(&dynamic_body[1], world, dt);
   oxb_dynamic2d_updaterest(&dynamic_body[2], world, dt);
   oxb_dynamic2d_updaterest(&dynamic_body[3], world, dt);

   oxb_dynamic2d_integrate4(dynamic_body, world, divided_dt);
 */
   for(size_t j = 0; j < 4; j++) {
    /*
    oxb_bvh2d_update(&world->_bvh2d, dynamic_body[j]._bvh_id, dynamic_body[j]._aabb);
    */
    bool resting = (dynamic_body[j]._flags & OXB_FLAG_REST_2D) != 0;
    dynamic_body[j]._island_id = oxb_island2d_acquire(&world->_island, resting, dynamic_body[j]._allocation);
   }
  }
  for(; i < dynamic_len; i++) {
   oxb_dynamic2d *dynamic_body = ((oxb_dynamic2d*)dynamic_container->_bytes) + i;
   
   /*
   oxb_dynamic2d_updaterest(dynamic_body, world, dt);

   oxb_dynamic2d_integrate(dynamic_body, world, divided_dt);
   oxb_bvh2d_update(&world->_bvh2d, dynamic_body->_bvh_id, dynamic_body->_aabb);
   */
   bool resting = (dynamic_body->_flags & OXB_FLAG_REST_2D) != 0;
   dynamic_body->_island_id = oxb_island2d_acquire(&world->_island, resting, dynamic_body->_allocation);
  }
  
  dynamic_len = dynamic_container->_size;
  
  /* process sleeping bodies (no integrate) */
  for(; i < dynamic_len; i++) {
   oxb_dynamic2d *dynamic_body = ((oxb_dynamic2d*)dynamic_container->_bytes) + i;
   /*
   oxb_dynamic2d_updaterest(dynamic_body, world, dt);
   */
   bool resting = (dynamic_body->_flags & OXB_FLAG_REST_2D) != 0;
   dynamic_body->_island_id = oxb_island2d_acquire(&world->_island, resting, dynamic_body->_allocation);
  }
 } else { /* if reset_frame */
  size_t i = 0;
  oxb_container *dynamic_container = &world->_pool2d._containers[OXB_POOL2D_TYPE_DYNAMIC_2D];
  size_t dynamic_len = world->_dynamic_active_size;

  for(; (i+4) <= dynamic_len; i+=4) {
   oxb_dynamic2d *dynamic_body = ((oxb_dynamic2d*)dynamic_container->_bytes) + i;

   oxb_dynamic2d_updaterest(&dynamic_body[0], world, dt);
   oxb_dynamic2d_updaterest(&dynamic_body[1], world, dt);
   oxb_dynamic2d_updaterest(&dynamic_body[2], world, dt);
   oxb_dynamic2d_updaterest(&dynamic_body[3], world, dt);

   oxb_dynamic2d_integrate4(dynamic_body, world, divided_dt);
   for(size_t j = 0; j < 4; j++) {
    oxb_bvh2d_update(&world->_bvh2d, dynamic_body[j]._bvh_id, dynamic_body[j]._aabb);
    oxb_dynamic2d_updatesleep(&dynamic_body[j], world);
   }
  }
  for(; i < dynamic_len; i++) {
   oxb_dynamic2d *dynamic_body = ((oxb_dynamic2d*)dynamic_container->_bytes) + i;

   oxb_dynamic2d_updaterest(dynamic_body, world, dt);
   
   oxb_dynamic2d_integrate(dynamic_body, world, divided_dt);
   oxb_bvh2d_update(&world->_bvh2d, dynamic_body->_bvh_id, dynamic_body->_aabb);
   oxb_dynamic2d_updatesleep(dynamic_body, world);
  }
 } /* if reset_frame */

 } /* solver */


 /* separate awake and sleeping bodies */
 if(world->_trigger_partition && !reset_frame) {
  active_dynamic_partition(world);
  world->_trigger_partition = false;
 }
 


 
 for(size_t iteration = 1; iteration < world->_substeps; iteration++) {

 for(size_t i = 0; i < world->_pool2d._containers[OXB_POOL2D_TYPE_JOINT_2D]._size; i++) {
  oxb_joint2d *joint = ((oxb_joint2d*)world->_pool2d._containers[OXB_POOL2D_TYPE_JOINT_2D]._bytes) + i;
  oxb_joint2d_presolve(joint, &world->_input);
 }

 for(size_t i = 0; i < world->_pool2d._containers[OXB_POOL2D_TYPE_JOINT_2D]._size; i++) {
  oxb_joint2d *joint = ((oxb_joint2d*)world->_pool2d._containers[OXB_POOL2D_TYPE_JOINT_2D]._bytes) + i;
  oxb_joint2d_solve(joint, &world->_input);
 }
 

 {
 size_t current_offset = 0;
 for(size_t i = 0; i < 32; i++) {
  size_t current_size = world->_manifold_partition[i];
  if(current_size > 0)
   oxb_solver2d_contact_presolve_iterate(world->_contacts._pool._bytes, current_offset, current_offset + current_size, &world->_input);
  current_offset += current_size;
 }
 {
  size_t current_size = world->_manifold_partition[32];
  if(current_size > 0)
   oxb_solver2d_contact_presolve_iterate(world->_contacts._pool._bytes, current_offset, current_offset + current_size, &world->_input);
 }
 }

 /* parallel solver */
 {
 size_t current_offset = 0;
 for(size_t i = 0; i < 32; i++) {
  size_t current_size = world->_manifold_partition[i];
  if(current_size > 0)
   oxb_solver2d_contact_solve_iterate(world->_contacts._pool._bytes, current_offset, current_offset + current_size, &world->_input);
  current_offset += current_size;
 }
 {
  size_t current_size = world->_manifold_partition[32];
  if(current_size > 0)
   oxb_solver2d_contact_solve_iterate_solo(world->_contacts._pool._bytes, current_offset, current_offset + current_size, &world->_input);
 }
 }
 
 
 {
  /* dynamic integration */
  oxb_container *dynamic_container = &world->_pool2d._containers[OXB_POOL2D_TYPE_DYNAMIC_2D];
  oxb_dynamic2d *dynamic_body = ((oxb_dynamic2d*)dynamic_container->_bytes);
  size_t dynamic_len = world->_dynamic_active_size;  
  oxb_dynamic2d_integrate_iterate(dynamic_body, 0, dynamic_len, world, divided_dt);
 }


 } /* iteration */


 world->_island_frame = (world->_island_frame + 1) % 128;
}








/**********************************************
*                world core
**********************************************/



oxb_world2d* oxb_world2d_create(const oxb_world2d_info *oxb_restrict const info) { 
 oxb_world2d *world = (oxb_world2d*)oxb_aligned_alloc((oxb_allocator*)&info->_allocator, sizeof(oxb_world2d));
 if(oxb_unlikely(!world)) {
  OXB_PANIC("oxb_world2d_create() : allocation failed. ");
 }
 oxb_memory_set(world, 0, sizeof(oxb_world2d));

 world->_allocator = info->_allocator;
 world->_gravity = info->_gravity;
 world->_substeps = info->_substeps;
 world->_linear_rest_threshold = info->_linear_rest_threshold;
 world->_angular_rest_threshold = info->_angular_rest_threshold;
 world->_rest_time_threshold = info->_rest_time_threshold;
 world->_input._penetration_slop = info->_penetration_slop;
 world->_max_omega = info->_max_omega;
 
 
 world->_worker_enqueue = info->_worker_enqueue;
 world->_worker_finished = info->_worker_finished;
 world->_worker_wait = info->_worker_wait;
 world->_worker_count = info->_worker_count;
 if(world->_worker_count > 0)
  world->_fences = (void**)oxb_aligned_alloc(&world->_allocator, sizeof(world->_worker_count) * sizeof(void*));

 assert(info->_substeps != 0);
 
 size_t initial_reserves[5] = {
 	info->_pool2d._dynamic_reserve,
 	info->_pool2d._kinematic_reserve,
 	info->_pool2d._static_reserve,
 	info->_pool2d._sensor_reserve,
 	info->_pool2d._joint_reserve
 };
 oxb_pool2d_create(&world->_pool2d, &world->_allocator, initial_reserves);
 
 oxb_contacthash2d_create(&world->_contacts, &world->_allocator, info->_contacthash2d._manifold_buckets_reserve);
 oxb_bvh2d_create(&world->_bvh2d, &world->_allocator, info->_bvh2d._node_reserve, info->_bvh2d._bump_reserve, info->_bvh2d._fat_margin);
 oxb_island2d_create(&world->_island, &world->_allocator, 5, 5);
 
 oxb_sensorhash2d_create(&world->_sensor_events, &world->_allocator, info->_contacthash2d._sensor_buckets_reserve);
 world->_pool2d._world = (void*)world;
 return world;
}


void oxb_world2d_destroy(oxb_world2d *oxb_restrict const world) {
 oxb_bvh2d_destroy(&world->_bvh2d);
 oxb_contacthash2d_destroy(&world->_contacts);
 oxb_pool2d_destroy(&world->_pool2d);
 oxb_island2d_destroy(&world->_island);
 oxb_sensorhash2d_destroy(&world->_sensor_events);

 if(world->_worker_count > 0)
  oxb_aligned_free(&world->_allocator, world->_fences);
 
 oxb_aligned_free(&world->_allocator, world);
}


oxb_pool2d* oxb_world2d_getpool2d(oxb_world2d *oxb_restrict const world) {
 return &world->_pool2d;
}

oxb_handle oxb_world2d_querypoint(oxb_world2d *oxb_restrict const world, oxb_vec2 point) {
	return oxb_bvh2d_querypoint(&world->_bvh2d, &world->_pool2d, point);
}

void oxb_world2d_step(oxb_world2d *oxb_restrict const world, const float dt) {
 if(world->_worker_count == 0)
  single_thread_pipeline(world, dt);
}

