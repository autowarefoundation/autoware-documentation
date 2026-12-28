# Point cloud type transition

Autoware plans to replace `point_cloud_msg_wrapper` with [`point_cloud_view`](https://github.com/autowarefoundation/point_cloud_view/blob/b1df727b51f0f03fa54c0fc52ea1045eab8b2495/docs/guide.md) in Core and Universe. The [workspace imports version 0.1.0](https://github.com/autowarefoundation/autoware/blob/930efdb886b7d9b4a055b0e390503b065ae08787/repositories/autoware.repos#L52-L55). The point structs, PCL registrations and `PointCloud2` message layouts stay the same.

## Transition

1. In `autoware_point_types`, define `point_cloud_view::point_traits` for `PointXYZIRC`, `PointXYZIRCT`, `PointXYZIRADRT`, `PointXYZIRCAEDT` and `PointXYZCPE`. Keep the old field generators so that existing Universe packages still build.
2. Switch the concatenation nodes, time synchronizer, standalone example, PTv3 and test helpers in Universe to the new layouts. Compare empty and populated messages and measure processing time on the same lidar scans.
3. Once Universe no longer uses the generators, remove them and the wrapper dependency from Core. Build and test the affected packages on ROS 2 Humble, Jazzy and Lyrical without the wrapper.
4. Once Autoware pins compatible releases of both repositories, remove the [wrapper import for Lyrical](https://github.com/autowarefoundation/autoware/blob/930efdb886b7d9b4a055b0e390503b065ae08787/repositories/autoware-lyrical.repos#L20-L23).

{{ diagram("images/point-types-timeline.svg", "Core keeps the old generators until Universe switches. The Lyrical import stays until Autoware pins both releases.") }}

## Reading and writing clouds

Use `view<T>` when a node requires an exact layout. If the fields have the expected names, types and counts but different offsets or order, `project<T>` reads them by name. Use `builder<T>` to write a cloud in the declared layout. Check each result before use.

The library does not convert units or change the meaning of a field. For example, `PointXYZIRCT::time_stamp` is a nanosecond offset from the cloud's header timestamp. When concatenation changes the header timestamp, it must adjust each offset to preserve the acquisition time. See [Point cloud fields](../../../design/autoware-architecture-v1/components/sensing/data-types/point-cloud.md#point-cloud-fields).

## Status in Autoware 2.0.0

The original plan targeted May 2026 for replacing raw copies with iterators, June for layout checks and a converter, and December for removing the iterator fallback. Autoware 2.0.0 (`autoware_core` 1.10.0 and `autoware_universe` 0.53.1) only completed part of that plan.

The [Core point types package](https://github.com/autowarefoundation/autoware_core/tree/384bcd47e6d2fd21e5954a915153aa5303b34a53/common/autoware_point_types) defines point structs, layout checks and field generators for `point_cloud_msg_wrapper`. The concatenation nodes and time synchronizer in Universe use the wrapper. Other nodes still use `memcpy`, `PointCloud2Iterator<>` or direct buffer access. This release has no general point type converter.

## Related work

The broader transition also covers direct buffer access, ROS iterators and a separate node to convert external point types to Autoware types. The [point type adapter in Autoware.Auto](https://gitlab.com/autowarefoundation/autoware.auto/AutowareAuto/-/blob/master/src/tools/point_type_adapter/src/point_type_adapter_node.cpp) is a reference for that node.

<!-- cspell:ignore urlize endfilter -->
<!-- markdownlint-disable MD034 -->

{% filter urlize %}

The migration issue tracks the library change in Core and Universe.

- https://github.com/autowarefoundation/autoware/issues/7510

The original plan covers the broader point type transition.

- https://github.com/autowarefoundation/autoware/issues/6708

The earlier compatibility work covers `PointXYZIRC` and `PointXYZIRCAEDT`.

- https://github.com/autowarefoundation/autoware_universe/pull/6996

The proposal to try `point_cloud_view` in the lidar blockage detector covers a separate converter that uses ROS iterators.

- https://github.com/orgs/autowarefoundation/discussions/7503

{% endfilter %}

<!-- markdownlint-enable MD034 -->
