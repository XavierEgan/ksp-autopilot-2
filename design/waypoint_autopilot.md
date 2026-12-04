First layer:
 - pitch_rate
 - roll_rate
 - yaw_damper

Second layer:
 - pitch_angle
 - bank_angle

Third layer:
 - TECS (directly sets thrust)
 - heading

the scope of waypointautopilot is specifically to get to a waypoint, and attempt to meet it at the correct velocity, heading, altitude, latitude and longitude

when a new waypoint is set, it first checks if it has enough distance to make the turn, if not it retuns false. It will still attempt to make the turn regardless.

in the update funciton, it sets 