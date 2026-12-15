# XCPS Dashboard

The dashboard is a read-only Qt Quick interface for the ROS 2 kitchen-robot
simulation. It displays skill results and structured explanation events; it
does not command the robot or display live navigation.

## What is included

- **Overview:** connection status, a welcome for Amir and Raya, event totals,
  and the latest skill result or explanation event.
- **Explanations:** event rule, taxonomy label, event ID, simulation time, and
  facts. Skill results retain their reported outcome and original message.
- **Execution history:** up to 100 combined events held in memory, searchable
  and filterable by outcome or explanation-event type. Clearing history affects
  this dashboard only.
- **Project summary:** project purpose and the `set`, `clean`, and `set_for_two`
  scenarios, with a button that copies the complete repository `README.md` to
  the system clipboard.
- **Settings:** light/dark themes, language selection, interface information,
  and the data-and-privacy notice.

The layout adapts to desktop, tablet, and phone widths. Desktop uses sidebar
navigation, tablet uses page tabs, and phone uses a page dropdown. English is
the default; German, Arabic, and Persian are selectable. Arabic and Persian
layouts use right-to-left mirroring. Theme and language preferences are stored
locally with Qt settings.

The greeting names are static interface text, not user accounts. The privacy
notice describes the current implementation; it is not a legal or compliance
certification.

## ROS data flow

The dashboard subscribes to two `std_msgs/msg/String` topics:

### Skill results: `/kitchen_skills/events`

Each message is JSON and must include:

| Field | Type | Meaning |
|---|---|---|
| `skill` | string | Skill identifier |
| `success` | boolean | Reported result |
| `message` | string | Skill's original explanation |
| `time` | number | Unix timestamp in seconds |
| `params` | string, object, or array | Optional skill parameters |

These are the only events that contribute to success and failure totals.

### Explanation events: `/kitchen/events`

Each message is JSON and must include:

| Field | Type | Meaning |
|---|---|---|
| `event_id` | string | Explanation event identifier |
| `time` | number | Simulation time in seconds |
| `rule` | string | Rule that produced the explanation |
| `taxonomy_leaf` | string | Explanation taxonomy category |
| `facts` | object | Structured facts associated with the event |

Explanation events have no success/failure outcome; the dashboard does not
classify them as either. The history supports searching their rule, event ID,
taxonomy label, and facts, and offers an explanation-only filter.

The connection indicator means a publisher is visible on either topic; it does
not mean that an event has already arrived. The topics use volatile delivery,
so messages published before the dashboard starts are not replayed.

Received events are retained in memory only, up to 100 combined entries, and
are not restored when the dashboard restarts. Theme and language preferences
are stored locally. The dashboard does not implement cloud analytics or upload;
ROS 2/DDS network exposure depends on the deployment configuration.

## Build and run

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select kitchen_dashboard
source install/setup.bash
QT_QPA_PLATFORM=xcb QT_QPA_PLATFORMTHEME=qt5ct \
  ros2 run kitchen_dashboard kitchen_dashboard
```

In another sourced terminal, run one of the supported behavior-tree scenarios
to produce skill events and, when explanation monitoring is enabled,
explanation events:

```bash
ros2 run kitchen_bt kitchen_bt_runner --scenario set
# or
ros2 run kitchen_bt kitchen_bt_runner --scenario clean
# or
ros2 run kitchen_bt kitchen_bt_runner --scenario set_for_two
```

These scenarios move objects in the simulation. Their completion and success
depend on the robot and navigation state.

## Local UI preview

`--preview-sample` enables clearly labelled local sample records when no live
events have arrived. They are held in a QML list model and are never published
to ROS. The preview uses a distinct ROS node name, window title, and settings
namespace:

```bash
QT_QPA_PLATFORM=xcb QT_QPA_PLATFORMTHEME=qt5ct \
  ros2 run kitchen_dashboard kitchen_dashboard --preview-sample
```

For an isolated build that does not replace the workspace install, see the
preview instructions in the repository's top-level `README.md`.
