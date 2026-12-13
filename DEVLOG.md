# 12/13/2026
Added the Flutter Windows simulator and deterministic Python validation runs in
`Rover/Simulator`. The optional UMRS scenarios compile the original coordinator
and A* planner against simulated I/O and time. Turn and excavation tests passed
on Linux. The default mission reached navigation and timed out after 900
simulated seconds. Windows verification steps are in
`Rover/Simulator/ANTIGRAVITY_WINDOWS_VERIFICATION.md`.

# 09/03/2025
Followed how-to guide from ROS to setup devcontainer. This did not work with windows. Chat recommended changing devcontainer.json file. Updated devcontainer.json file with recomended changes. ROS is working. RVIZ is not.
AM
