
Task:

Need to buy:
1. Feetech HD1901M servo (source spelling)
2. S2 battery (rated 7.4V)
3. ToF  
### The Primitive Library API

| Category           | Primitive                          | Implementation                                               |
| ------------------ | ---------------------------------- | ------------------------------------------------------------ |
| **Policy-based**   | `stand()`                          | Learned balance policy, or walking policy with zero velocity |
|                    | `sit()` / `stand_up()`             | Learned posture-transition policy                            |
|                    | `walk(vx, vy, yaw_rate, duration)` | PPO walking policy                                           |
|                    | `turn(angle)`                      | Heading controller wrapping the PPO walking policy           |
|                    | `kick(side)`                       | Learned kick policy                                          |
| **Direct-control** | `look(yaw, pitch)`                 | Explicit head/neck position controller                       |

## What we're gonna do

from end 2 end. 

1. 3d print components we need
2. buy some hardware
3. assemble into a duck
4. calibrate it to work
5. train a behavior policy(to make it stand, sit, turn left & right or even dance) using PPO in simulation
6. design a task planner to teach it to do some task, maybe go pick a garbage throw it into the bin

our existing motor match duck's motor?

inspiration:
duck design
https://microduckrobot.org/diy/open-duck-mini/
https://github.com/fanhao375/microduck-replica/blob/master/README.en.md
task planning
https://github.com/RLinf/RPent
https://www.bilibili.com/video/BV19anw6DESQ/?spm_id_from=333.337.search-card.all.click&vd_source=10b2e81d4aa616b24e1b48ff57961a31




## Progress

### Current:
1. bought everything

Hardware  that still waiting:
1. Battery - 12/2
2. Waveshare - 12/7


CAD stuff:
1. Done : 1 - 7
2. Undone

Start doing the simulation ( need urdf )
Where do simulation : issac? mujoco?
fine tune : policy of 
1. kick soccer

### Todo
1. CAD the housing
2. make the urdf
3. start simulation
4. check what is the default policy provided already
5. fine-tune default policy

 


## Work Breakdown
1. performance matrices
2. report writing
3. showcase / website build







accompany robot
pick stuff from someplace and give to me
sorting cube with colors
play chess
play TicTacToe
