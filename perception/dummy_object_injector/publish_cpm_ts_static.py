#!/usr/bin/env python3

# ==============================================================================
# MIT License
#
# Copyright (c) 2023-2025 Institute for Automotive Engineering (ika), RWTH Aachen University
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
# ==============================================================================

import math
import rclpy
from rclpy.node import Node
from etsi_its_cpm_ts_msgs.msg import *
import utils

class Publisher(Node):

    def __init__(self):

        super().__init__("cpm_publisher")
        topic = "/vehicle_7303/CPM"
        self.publisher = self.create_publisher(CollectivePerceptionMessage, topic, 1)
        self.timer_period = 0.1  # seconds
        self.timer = self.create_timer(self.timer_period, self.publish)
        self.get_logger().info(f"CPM Publisher node has been started. The message will be published at {1/self.timer_period:.0f} Hz on topic: {topic}")

        self.tracked = [
            {
                "id": 0,
                "x_m": 3786.5321502619836,
                "y_m": 73801.82902405396,
                "z_m": 19.70637253503027,
                "length_m": 4.14,
                "width_m": 1.85,
                "height_m": 1.17,
            },
        ]

    def publish(self):

        now = self.get_clock().now()
        now_ns = now.nanoseconds
        msg = CollectivePerceptionMessage()

        msg.header.protocol_version.value = 2
        msg.header.message_id.value = msg.header.message_id.CPM
        msg.header.station_id.value = 7303

        msg.payload.management_container.reference_time.value = utils.get_t_its(now_ns)
        msg.payload.management_container.reference_position.latitude.value = int(40.628507 * 1e7)
        msg.payload.management_container.reference_position.longitude.value = int(-8.733892 * 1e7)
        try:
            altitude_cm = int(self.tracked[0]["z_m"] * 1e2) if self.tracked and "z_m" in self.tracked[0] else 0
            msg.payload.management_container.reference_position.altitude.value = altitude_cm
            msg.payload.management_container.reference_position.altitude.confidence.value = msg.payload.management_container.reference_position.altitude.confidence.UNAVAILABLE
        except Exception:
            pass

        try:
            msg.payload.management_container.reference_position.confidence.value = msg.payload.management_container.reference_position.confidence.UNAVAILABLE
        except Exception:
            pass

        try:
            # how stale the CPM can be (ms)
            msg.payload.management_container.generation_delta_time.value = 100
        except Exception:
            pass

        cpm_container = WrappedCpmContainer()
        cpm_container.container_id.value = cpm_container.CHOICE_CONTAINER_DATA_ORIGINATING_VEHICLE_CONTAINER

        originating_vehicle_container = OriginatingVehicleContainer()
        originating_vehicle_container.orientation_angle.value.value = originating_vehicle_container.orientation_angle.value.UNAVAILABLE
        originating_vehicle_container.orientation_angle.confidence.value = originating_vehicle_container.orientation_angle.confidence.UNAVAILABLE

        cpm_container.container_data_originating_vehicle_container = originating_vehicle_container
        msg.payload.cpm_containers.value.array.append(cpm_container)

        cpm_container = WrappedCpmContainer()
        cpm_container.container_id.value = cpm_container.CHOICE_CONTAINER_DATA_PERCEIVED_OBJECT_CONTAINER

        perceived_object_container = PerceivedObjectContainer()
        perceived_objects = []
        origin_x_m = self.tracked[0]["x_m"] if self.tracked else 0.0
        origin_y_m = self.tracked[0]["y_m"] if self.tracked else 0.0
        origin_z_m = self.tracked[0]["z_m"] if self.tracked else 0.0

        for to in self.tracked:

            perceived_object = PerceivedObject()
            perceived_object.object_id_is_present = True
            perceived_object.object_id.value = int(to["id"])
            perceived_object.measurement_delta_time.value = 10

            x_val = int((to["x_m"] - origin_x_m) * 1e2)
            y_val = int((to["y_m"] - origin_y_m) * 1e2)
            z_val = int((to["z_m"] - origin_z_m) * 1e2)

            perceived_object.position.x_coordinate.value.value = x_val
            perceived_object.position.x_coordinate.confidence.value = perceived_object.position.x_coordinate.confidence.UNAVAILABLE
            perceived_object.position.y_coordinate.value.value = y_val
            perceived_object.position.y_coordinate.confidence.value = perceived_object.position.y_coordinate.confidence.UNAVAILABLE
            perceived_object.position.z_coordinate_is_present = True
            perceived_object.position.z_coordinate.value.value = z_val
            perceived_object.position.z_coordinate.confidence.value = perceived_object.position.z_coordinate.confidence.UNAVAILABLE

            perceived_object.velocity_is_present = False

            perceived_object.object_dimension_x_is_present = True
            perceived_object.object_dimension_x.value.value = int(math.ceil(to["length_m"] * 10.0))
            perceived_object.object_dimension_x.confidence.value = perceived_object.object_dimension_x.confidence.UNAVAILABLE
            perceived_object.object_dimension_y_is_present = True
            perceived_object.object_dimension_y.value.value = int(math.ceil(to["width_m"] * 10.0))
            perceived_object.object_dimension_y.confidence.value = perceived_object.object_dimension_y.confidence.UNAVAILABLE
            perceived_object.object_dimension_z_is_present = True
            perceived_object.object_dimension_z.value.value = int(math.ceil(to["height_m"] * 10.0))
            perceived_object.object_dimension_z.confidence.value = perceived_object.object_dimension_z.confidence.UNAVAILABLE

            perceived_objects.append(perceived_object)

        perceived_object_container.number_of_perceived_objects.value = len(perceived_objects)
        perceived_object_container.perceived_objects.array.extend(perceived_objects)

        cpm_container.container_data_perceived_object_container = perceived_object_container
        msg.payload.cpm_containers.value.array.append(cpm_container)

        self.get_logger().info(
            "Publishing CPM with 1 perceived object")
        self.publisher.publish(msg)

if __name__ == "__main__":

    rclpy.init()
    publisher = Publisher()
    rclpy.spin(publisher)
    rclpy.shutdown()
