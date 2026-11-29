how do we reach a node at a specific heading?

i propose the following solution:


when we recieve a new waypoint, check if we can make the turn
    $$
    e = \text{cross track error}\\
    H = \text{waypoint heading}\\
    \Delta \psi= \text{our track} - H\\
    r = \frac{V_{tas}^2}{g \tan(\phi_{max})}\\
    a = \text{along track distance to the waypoint (negative if past it)}\\
    \theta_i = \text{max intercept angle (45°)}\\
    d_{needed} = 1.5 \left( \frac{|e|}{\tan(\theta_i)} + r \right)
    $$

if we are already on the line (small $|e|$ and $|\Delta \psi|$) then $d_{needed} = 0$, so a close node right in front of us on final is fine

we can make the turn if $a \ge d_{needed}$ and $|\Delta \psi| \le 90°$. set_waypoint returns this. if we cant make it, the outer autopilot decides what to do (go around, add a node etc)

we follow the line through the waypoint the same way as centerline following
    $$
    \text{heading} = H + \text{clamp}(\text{PID}(e), -\theta_i, \theta_i)
    $$

if $a < 0$ and at_waypoint didnt pass, WaypointCompletionReport.missed is true. we keep following the line until the outer autopilot gives us a new waypoint
