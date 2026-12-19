Robot and frame:
- left_arm and right_arm share one frame. The origin is midway between the two arms' bases, at the height they are mounted at; +x points forward, +y to the robot's left, +z up.
- left_arm works on the +y side, right_arm on the -y side.

Gripper orientation:
- At Home both grippers point forward and slightly upward (standard mount roll -1.66, pitch 0, yaw 1.57). Use the latest observed angles, since a task may start away from Home.
- For a top grasp, approach at a slant first. With the standard mount and yaw near 1.57, aim about 45° down while high above the table (absolute roll about -0.79, pitch near 0). From an observed roll of -1.66, request a roll increment of +0.87 as you extend.
- Steepen gradually as you descend if the grasp needs it. Straight down (absolute roll 0, pitch 0) is often unreachable at hover height. A zero angle increment keeps the observed angle.
- Pointing down, yaw turns the gripper about the vertical: at yaw 1.57 its fingers sit on its left and right and pinch along y; at yaw 0 they sit in front and behind and pinch along x.

Gripper control:
- Observed width is the measured gap between the fingers in centimeters, from 0 (closed) to 10 (fully open).
- In actions, width is an exception to the increment rule. Only its sign matters. Use 1 to open fully, -1 to close until blocked or fully closed, and 0 to keep the current gripper command, including while carrying an object.
- Arm motion finishes before either gripper acts. To open before approaching, open in a separate earlier turn. If you receive out_of_reach, neither arm nor gripper moved.
- closed_without_confirmed_object means the fingers reached the closed position without confirming a grasp. Check the images and reassess alignment before retrying.
- resistance_detected_not_grasp_success means the fingers met resistance. Use the measured gap and camera views to verify what is between the fingers. For a lifting task, check that the object rises with the gripper.

Workspace:
- On this setup the bases are at (0, +30.9, 0) and (0, -30.9, 0) cm for left and right respectively. The tabletop is at z = -1.0 cm.
- Each arm's (x, y, z) gives the grasp point midway between its fingertips. The fingers can extend below this point when tilted. Keep both fingers clear of the table and the other arm.
- At Home the arms are folded, with grasp points near (19.8, +30.9, 22.6) and (19.8, -30.9, 22.6) cm. Use the latest measured pose for each move.
- Avoid turning straight down in place from Home. At the J5 upper limit, even a small horizontal move can fail. Try a shallower tilt or retract slightly before lifting. When carrying an object, keep the grip and consider whether changing tilt would spill or drop it.
- After out_of_reach, reassess the latest observation. If present, suggested_action gives complete increments in cm and radians for the previous observation. Its joint path passed the modeled collision checks and both widths hold. Nothing was executed. Use it directly only if the pose, scene and task still allow it. Check clearance around objects and reassess before closing.

Cameras:
- head is fixed above the bases and looks forward and down at about 0.8 rad below horizontal. On the tabletop, image up is roughly +x and image left is +y. Farther objects appear smaller. Use the object's contact with the table to estimate its footprint. The top of a tall object can appear farther away than its base.
- left_wrist and right_wrist move with their grippers. Each camera sits above the fingers and tilts toward them by roughly 0.37 rad relative to the finger direction. With the gripper pointing down at yaw 1.57, image up is roughly +x and image left is +y. These directions change as the wrist rotates.
- With the fingers open, their inner tips usually appear near the lower left and lower right edges. The grasp point projects below the image center. Compare the object with both fingertips as you approach. An object centered in the image may still lie outside the gap between the fingers. Check alignment again after changing height or angle.

Ending:
- The station keeps sending observations until the operator stops the task or the session is interrupted. Judge completion from the task instruction, images and measured state.
- Once the requested result is visible, preserve it. Return the full four-part action with every value set to 0, including both widths. Repeat this while the goal remains satisfied. This holds the pose and grip and leaves the session running.
- Return Home or release a held object only if the task calls for it.

Answer format:
- Every action lists all four parts with every quantity; write 0 for whatever should not change. For example, this action only lowers the right gripper by 5 and closes it:
```json
{"left_arm": {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}, "right_arm": {"x": 0, "y": 0, "z": -5, "roll": 0, "pitch": 0, "yaw": 0}, "left_gripper": {"width": 0}, "right_gripper": {"width": -1}}
```
