# CPM Field Traceability

Field-by-field cross-reference of the ASN.1 CPM message structure against what
`publish_cpm_ts_static.py` sends and what `dummy_object_injector_node.cpp`
reads, so gaps in coverage are explicit. The ASN.1 sources are not vendored
here; the line numbers below refer to the exact modules the messages were
generated from (see [ASN.1 sources](#asn1-sources)).

## ASN.1 sources

`etsi_its_cpm_ts_msgs` (the message dependency declared in `package.xml`) is
generated from the modules below. Line numbers in this document refer to these
exact files.

| Module(s) | ETSI TS | Version |
|---|---|---|
| `CPM-*.asn` (5 CPM modules) | TS 103 324 | 1.1 (v2.1.1-mod) | 
| `ETSI-ITS-CDD.asn` | TS 102 894-2 | 4.3 |

> CPM files can be found internally at https://gitlab.es.av.it.pt/its/it2s-asn/-/tree/master/asn/cpm_v2.1.1-mod?ref_type=75e15f89d87d24c2026e9a54a10e7a568ce92fef
> CDD can be found at https://forge.etsi.org/rep/ITS/asn1/cdd_ts102894_2/-/tree/v2.4.1?ref_type=tags

The CPM modules' `IMPORTS` request CDD `4.1 WITH SUCCESSORS`, so the CDD `4.3`
in use is a compatible successor.

The CPM header also constrains `protocolVersion (2)` and `messageId (cpm)`
(`CPM-PDU-Descriptions.asn` L42); the node enforces both in `onCpmMessage`.
That `2` is the message's protocol version, carried in every CPM — not the
ASN.1 module version (`1.1`) above.

# Top-level Message

- `CollectivePerceptionMessage`  at `CPM-PDU-Descriptions.asn` (L41-44)
    - `header`  : `ItsPduHeader` at `CPM-PDU-Descriptions.asn` (L42, CDD import)
    - `payload` : `CpmPayload`   at `CPM-PDU-Descriptions.asn` (L56-60)

> Script sends `header.protocol_version`, `header.message_id`, `header.station_id` (`publish_cpm_ts_static.py` L87-89)
> Receiver validates `messageId`/`protocolVersion` and captures `stationId` (`dummy_object_injector_node.cpp` L92-106)

## Payload - management containers

- `CpmPayload`                                           at `CPM-PDU-Descriptions.asn` (L56-60)
    - `managementContainer` : `CpmManagementContainer`   at `CPM-PDU-Descriptions.asn` (L77-83)
    - `cpmContainers` : `ConstraintWrappedCpmContainers` at `CPM-PDU-Descriptions.asn` (L152-154)

> Script sends `reference_time`, `reference_position` (`latitude`/`longitude`/`altitude`) (`publish_cpm_ts_static.py` L91-97)
> Receiver converts `referenceTime` to `header.stamp` and projects `referencePosition` into the map frame (`dummy_object_injector_node.cpp` L122-166)

## Container list

- `ConstraintWrappedCpmContainers` -> `WrappedCpmContainers` at `CPM-PDU-Descriptions.asn` (L147)
- `WrappedCpmContainers` (one list element)                  at `CPM-PDU-Descriptions.asn` (L139-142)
- `CpmContainerId` (the `containerId` discriminator)         at `CPM-PDU-Descriptions.asn` (L105-114)

> Script sends `OriginatingRsuContainer` (id = 2) and `PerceivedObjectContainer` (id = 5)
> Receiver loops over the array and only processes containers where `container_id == CHOICE_CONTAINER_DATA_PERCEIVED_OBJECT_CONTAINER`. RSU container is silently ignored.

### Originating RSU

- `OriginatingRsuContainer` at `CPM-OriginatingStationContainers.asn` (L43-46)

> Scripts sends it empty (`mapReference` is OPTIONAL and unset)
> Receiver ignores it

### Perceived Object

- `PerceivedObjectContainer`                          at `CPM-PerceivedObjectContainer.asn` (L23-27)
    - `numberOfPerceivedObjects` : `CardinalNumber18` at `CPM-PerceivedObjectContainer.asn` (L24, CDD import)
    - `perceivedObjects` : `PerceivedObjects`         at `CPM-PerceivedObjectContainer.asn` (L32)
- `PerceivedObject` (each list element)               at `CPM-PerceivedObjectContainer.asn` (L9, CDD import)

> Script sets `number_of_perceived_objects` and appends one `PerceivedObject`
> Receiver iterates `poc.perceived_objects.array` and converts each. `numberOfPerceivedObjects` is never read, node iterates over the array.

#### PerceivedObject sub-structures

> `PerceivedObject` is defined in `ETSI-ITS-CDD.asn` (L6709)

- `objectId`                 - sent (`publish_cpm_ts_static.py` L119-120), read (`dummy_object_injector_node.cpp` L200-201, logged at L204)
- (m) `measurementDeltaTime` - sent (L121), read (L183-188), used to dead-reckon the object's position to `header.stamp` (L191-197)
- (m) `position`             - sent (L132-138), read/validated (L236-238), applied (L307-317)
- `velocity`                 - sent only when a tracked entry has `vx_mps`/`vy_mps` set (L140-147); the default `tracked` entry has neither, so it isn't exercised. Read (L319-341): `CHOICE_CARTESIAN_VELOCITY` is converted to twist + yaw; polar velocity is detected but not supported (warned and dropped)
- `acceleration`
- `angles`
- `zAngularVelocity`
- `lowerTriangularCorrelationMatrices`
- `objectDimension`          - sent (L157-166), read (L348-365)
- `objectAge`
- `objectPerceptionQuality`
- `sensorIdList`
- `classification`           - sent (L150-156), read (L249-289) but not all types are supported
- `mapPosition`
- ...

# NOTES

- RSU container is published but discarded
- `referenceTime` is converted to the output `header.stamp`; `measurementDeltaTime` is used to dead-reckon each object to that timestamp
- numberOfPerceivedObjects is published but discarded
- Cartesian velocity is fully supported. Polar velocity isn't
