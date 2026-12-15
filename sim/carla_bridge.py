"""CARLA version of the plant. Same interface as sim.plant.Plant.

UNTESTED: written without access to a CARLA server. Expect to fix small API details
(spawn points, map name) on your machine. Written for the CARLA 0.9.x / 1.0 Python API.

Scenario: ego and lead car on a straight road, lead brakes hard at Scenario.lead_brake_time.
Runs CARLA in synchronous mode so every plant step is exactly one simulator tick.
Fog scenarios also switch CARLA's weather to dense fog, so the camera view matches the data.
Sensor health and visibility are taken from the scenario (no real sensor models yet).
"""
import math

import carla

from sim.plant import CLEAR_VISIBILITY, MAX_DECEL, SENSOR_RANGE, Scenario


class CarlaPlant:
    def __init__(self, scenario: Scenario = None, host="127.0.0.1", port=2000,
                 dt=0.01, town="Town04"):
        scenario = scenario or Scenario()
        self.sc, self.dt, self.t = scenario, dt, 0.0
        self.client = carla.Client(host, port)
        self.client.set_timeout(20.0)
        self.world = self.client.get_world()
        if not self.world.get_map().name.endswith(town):
            self.world = self.client.load_world(town)

        self._orig_settings = self.world.get_settings()
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = dt
        self.world.apply_settings(settings)

        bp_lib = self.world.get_blueprint_library()
        bp = bp_lib.filter("vehicle.tesla.model3")[0]
        cmap = self.world.get_map()

        # Pick a spawn point with a long straight road ahead (good enough on Town04 highways).
        ego_tf = cmap.get_spawn_points()[0]
        ego_wp = cmap.get_waypoint(ego_tf.location)
        length = 4.8  # approx. Model 3 length; replaced by bounding box below
        lead_wp = ego_wp.next(scenario.initial_gap + length)[0]
        lead_tf = lead_wp.transform
        lead_tf.location.z += 0.5

        self.ego = self.world.spawn_actor(bp, ego_tf)
        self.lead = self.world.spawn_actor(bp, lead_tf)
        self.world.tick()
        self.length = 2 * self.ego.bounding_box.extent.x

        self.collided = False
        col_bp = bp_lib.find("sensor.other.collision")
        self.col_sensor = self.world.spawn_actor(col_bp, carla.Transform(), attach_to=self.ego)
        self.col_sensor.listen(lambda _: setattr(self, "collided", True))

        for actor, speed in ((self.ego, scenario.ego_speed), (self.lead, scenario.lead_speed)):
            fwd = actor.get_transform().get_forward_vector()
            actor.set_target_velocity(carla.Vector3D(fwd.x * speed, fwd.y * speed, 0.0))
        self.world.tick()
        self._last_ego_speed = self.ego_speed
        self._fog_on = False

    # --- same interface as sim.plant.Plant ---
    @staticmethod
    def _speed(actor):
        v = actor.get_velocity()
        return math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)

    @property
    def ego_speed(self):
        return self._speed(self.ego)

    @property
    def lead_speed(self):
        return self._speed(self.lead)

    @property
    def ego_accel(self):
        return (self.ego_speed - self._last_ego_speed) / self.dt

    @property
    def gap(self):
        d = self.ego.get_location().distance(self.lead.get_location())
        return d - self.length  # bumper to bumper, both cars same model

    @property
    def visibility(self):
        fog = self.sc.fog_time is not None and self.t >= self.sc.fog_time
        return self.sc.fog_visibility if fog else CLEAR_VISIBILITY

    @property
    def camera_ok(self):
        return self.sc.camera_fail_time is None or self.t < self.sc.camera_fail_time

    @property
    def lidar_ok(self):
        return self.sc.lidar_fail_time is None or self.t < self.sc.lidar_fail_time

    @property
    def lead_valid(self):
        return self.gap <= min(SENSOR_RANGE, self.visibility) and (self.camera_ok or self.lidar_ok)

    def _update_weather(self):
        if self.sc.fog_time is not None and not self._fog_on and self.t >= self.sc.fog_time:
            w = self.world.get_weather()
            w.fog_density = 90.0
            w.fog_distance = 0.0
            self.world.set_weather(w)
            self._fog_on = True

    @property
    def done(self):
        stopped = self.ego_speed < 0.1 and self.lead_speed < 0.1
        return self.collided or stopped or self.t >= self.sc.duration

    def step(self, brake_pct: float):
        self._last_ego_speed = self.ego_speed
        brake = max(0.0, min(100.0, brake_pct)) / 100.0
        # Ego: hold speed with a simple P controller unless braking.
        if brake > 0.0:
            self.ego.apply_control(carla.VehicleControl(throttle=0.0, brake=brake))
        else:
            err = self.sc.ego_speed - self.ego_speed
            self.ego.apply_control(carla.VehicleControl(throttle=max(0.0, min(1.0, 0.5 * err + 0.3)), brake=0.0))
        # Lead: cruise, then brake hard. CARLA brake is 0..1; map the scenario decel to it.
        if self.t >= self.sc.lead_brake_time:
            self.lead.apply_control(carla.VehicleControl(throttle=0.0, brake=min(1.0, self.sc.lead_decel / MAX_DECEL)))
        else:
            err = self.sc.lead_speed - self.lead_speed
            self.lead.apply_control(carla.VehicleControl(throttle=max(0.0, min(1.0, 0.5 * err + 0.3)), brake=0.0))
        self._update_weather()
        self.world.tick()
        self.t += self.dt

    def close(self):
        for actor in (self.col_sensor, self.ego, self.lead):
            if actor is not None and actor.is_alive:
                actor.destroy()
        self.world.apply_settings(self._orig_settings)
