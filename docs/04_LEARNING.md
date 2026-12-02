# Learning

How the robot learns to keep walking when one or two of its joints break. How
to run the training is described in [02_USAGE.md](02_USAGE.md#learning).

## Motivation

A walking robot depends on all of its actuators. If a single one fails, that
leg can no longer carry the robot as planned, and a gait made for six legs makes
it tip over to that side, drift off course or get stuck. A robot on a long
navigation task should not have to stop there: it still has enough working legs
to reach its goal.

Writing a separate gait by hand for every possible fault would be a lot of work,
because each combination of broken joints needs its own way to balance. Instead,
one policy learns to handle all of them.

## Learning Problem

The robot knows which joints are broken and holds those legs clear of the
ground. The policy has to find out how the remaining legs should move, so that
the robot:

- keeps its balance,
- follows the commanded velocity and direction,
- keeps its body level.

It does this many times a second. Each time it sees the state of the robot and
answers with small changes to the walk: where to put the feet, where to hold the
body above them, and how to correct each joint.

The policy is trained with reinforcement learning in MuJoCo. It tries out
changes, gets a reward for how well the robot walks, and slowly prefers what
earned more.

## Environment Setup

In each episode the robot starts standing, gets a fault and a velocity command,
and has to walk until the time is up. If it falls, the episode ends early.

These things change from one episode to the next:

- **Fault:** one leg or two, one on each side at most, with a random joint
  broken at a random angle.
- **Command:** walking forward, backward or sideways, turning, or standing still.
- **Physics:** friction, weight, motor strength and delay vary, so that the
  policy also works in a simulator or on a robot that behaves a little
  differently.
- **Start:** the feet and the body sometimes begin in shifted positions, so that
  the policy sees many situations early.

The robot is symmetric, so a fault on the left is shown to the policy as its
mirror image on the right. It has to learn each case only once.

The code is in `learning/envs/env.py`.

## Reward Function

The reward is calculated after every control step and added up over the episode.
This is the current version, in which a perfect episode earns 500 points:

```
reward = 0.35 · balance + 0.25 · straight + 0.25 · speed + 0.15 · level - penalties
```

Each of the four parts is between 0 and 1:

| Part | Weight | How it is calculated |
|---|---|---|
| Balance | 0.35 | How far the centre of gravity is inside the feet on the ground. Zero for the most part if a faulty leg touches the ground |
| Straight | 0.25 | Angle between where the robot faces and where it should face. Half the points at 8° |
| Speed | 0.25 | Difference to the commanded velocity. Half the points at 40 % of the command |
| Level | 0.15 | Tilt of the body. Half the points at 5° |

Straight, speed and level use the same curve, where `half` is the error that
earns half the points:

```
points = 1 / (1 + (error / half)²)
```

The penalties are taken off for:

- outputs that change abruptly from one step to the next,
- legs that touch each other or the body,
- joints that move faster than 3.5 rad/s.

## Network

The policy is a neural network. It takes the state of the robot, passes it
through two hidden layers with ELU activation, and gives the changes to the walk:

![The policy network: 130 inputs in six groups, two hidden layers of 256 neurons, and 32 outputs for joint corrections, foot places and body place](images/network.svg)

Every output is a number from -1 to 1, which is then scaled:

| Output | Count | What it changes | At most |
|---|---|---|---|
| Joint corrections | 18 | A small angle added to each of the three joints of every leg | 0.3 rad |
| Foot places | 12 | Where each foot is put down, forward and sideways | 0.15 m |
| Body place | 2 | Where the body is held above the feet, forward and sideways | 0.1 m |

If all outputs are zero, the robot walks its plain slow gait. The policy only
adjusts a walk that already exists.

**What is optimized:** the weights and biases, the lines in the diagram. Training
searches for the values that earn the highest reward per episode. The policy has
107,584 of these parameters, including one per output for how much it explores
during training.

A second network, the value network, is trained alongside it. It has the same
inputs and hidden layers but only one output: how much reward it expects from
here on. The training uses it to tell whether an action turned out better or
worse than expected. It has 99,585 parameters and is not needed on the robot.

## Optimizer

The networks are trained with PPO (Proximal Policy Optimization) from
Stable-Baselines3, using the Adam optimizer. Several simulations run in
parallel. After each round, PPO improves the networks with the collected steps,
but limits how much the policy may change at once, which keeps the training
stable.

| Current setting | Value |
|---|---|
| Learning rate | 3e-4, falling to 3e-5 (from 1e-4 when continuing a model) |
| Steps per round | 8 simulations × 4096 |
| Batch size | 4096 |
| Passes over the data | up to 10, stops early if the policy changes too much |
| Discount factor | 0.995 |
| Clip range | 0.2 |

These are set in `learning/train/train.py`.

## Training Result

Current trained model: `trained_model_wave_gait_2026-11-14_20-14`

On the robot it is used under the name `learned_wave_gait_leg_fault`.

### Reward

![Reward per episode during training, for one and two faulty legs, compared with the robot without the policy and the healthy robot](images/063_training_reward.png)

The dashed lines are the same robot without the policy. This training continued
from an earlier model, so the policy is already better than them at the start.

### Sample Run

The robot is told to walk straight ahead for 20 s, with the right middle
femur and the left rear coxa broken (red). The GIF plays at twice the real speed.

![Three walks next to each other: the healthy robot, the robot with a fault and no model, and the robot with the same fault and the trained model](images/064_walk_femur_rm_coxa_lr.gif)

Without the model the robot gets 19 cm far and ends up turned 13° off course.
With it, the robot gets 25 cm far and is 8° off course. The healthy robot
gets 34 cm.

### Balance

The tilt of the body during the same three walks:

![Tilt of the body over time for the three walks](images/065_tilt_femur_rm_coxa_lr.png)

Without the model, the robot tips by about 15° in every gait cycle. With it, the
largest tilt is 8° at the start and about 7° after that.
