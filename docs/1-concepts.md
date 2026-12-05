# 1. How it works

This page explains the ideas with no code. Read it once and the commands in
the other pages will make sense.

## The robot's whole brain is one small formula

Ten times a second the robot does this:

1. The camera takes a gray picture, 160 pixels wide and 120 tall.
2. The encoder turns the picture into a short list of numbers.
3. The head multiplies those numbers by weights, adds them up, and
   squashes the result into the range -1 to 1.
4. Two numbers come out: the power for the left wheel and for the right
   wheel. -1 is full reverse, 0 is stop, 1 is full forward.

Encoder plus head is called a policy. There is no memory beyond the last
few pictures, no map and no plan. The robot reacts to what it sees.

A policy here has between about 20 and 300 numbers in it. Those numbers are
called its parameters, and the full list is its genome.

## Two encoders

### Glimpse

The robot looks at only `k` points in the picture, for example 8.
Each point gives one brightness between 0 and 1. The robot also keeps the
readings from the previous picture or two (`stack`), so it can tell whether
something is getting brighter or moving. Where those 8 points sit is part of
the genome. Nobody tells the robot where to look. It finds out.

### SCOPE

The picture is converted with a discrete cosine transform (DCT),
the same step JPEG uses. The result describes the picture as a sum of smooth
waves: one number for the overall brightness, a few for "brighter on the left
than the right", "brighter at the top than the bottom", and so on up to finer
detail. The robot keeps the `k` x `k` numbers for the coarsest waves and
throws the rest away. Optionally the smallest of those are set to zero too
(`sparsity`). Nothing in this encoder is learned. It is a fixed way of
shrinking 19,200 pixels to, say, 64 numbers.

## Two heads

### Affine

Every encoder number gets one weight per wheel, plus one extra
number per wheel called the bias. With 16 encoder numbers and 2 wheels that is
16 x 2 + 2 = 34 parameters.

### Bilinear

The encoder numbers are arranged in a grid, and the head uses
one weight per row and one per column per wheel instead of one per cell. It
needs far fewer parameters: an 8 x 8 grid and 2 wheels take 8 + 16 + 2 = 26.

Any encoder works with any head. Glimpse with affine and SCOPE with bilinear
are the usual pairings.

## Nobody writes the numbers. They are evolved.

You do not set the parameters by hand, and there is no training data. The
method is trial and error, organized:

1. Start with a batch of random genomes (the population), 24 of them.
2. Try each one: let it drive the robot for ten seconds and score how well it
   did. That score is its fitness.
3. Make a new batch that resembles the better ones, with small random changes.
4. Repeat. Each round is a generation.

The search method is called CMA-ES. All you need to know about it is that it
keeps a "current best guess" and a spread around it, moves the guess toward
what scored well, and narrows the spread as it gets more sure. The spread is
printed as `sigma` while it runs.

## Fitness: what "doing well" means

Two tasks are built in.

### follow

There is a target, such as a white ball. Fitness is
`1 - (average distance to the target during the episode) / (distance at the start)`.

- 0 means the robot never got closer on average. Standing still scores 0.
- Close to 1 means it reached the target almost at once.
- Below 0 means it drove away.

### locomotion

No target. Fitness is how far the robot ended from where it
started, in meters, in a straight line.

That is all the feedback the search gets. It is never told how to follow,
only how close it stayed.

## Episodes, training and held-out scores

One trial run is an episode. Luck plays a part in a single episode: the
robot might start facing the target. To be fair, a genome is scored on several
episodes with different starting positions and the scores are averaged.

During evolution the same 10 starting positions are used again and again. A
genome can get good at exactly those 10. So when evolution finishes, the
result is scored again on 100 starting positions it has never seen. That is
the held-out score, and it is the one to believe. It is always lower than
the training score.

## Simulator and real robot

Evolution needs thousands of episodes. On a real robot each one takes ten
seconds plus the time to put the robot back. In the simulator an episode takes
a tenth of a second.

The simulator in this project is simple: a square arena with a checkered
floor, four walls and a bright ball, seen through a made-up camera. It moves
the robot with basic arithmetic. It is good for learning the tools, for
comparing settings and for getting a starting point. It is not your robot. A
policy evolved only in the simulator will usually behave badly on the real
thing, because real motors, real light and a real floor all differ.

The route that works:

1. Evolve in the simulator until you understand the process.
2. Move the result to the robot as a starting point.
3. Continue evolving on the robot itself.

## What the target must look like

A glimpse policy reads the brightness of a handful of pixels. It can find a
target only if the target's brightness differs clearly from everything else
in view. A white ball on a dark floor works. A gray ball on a gray floor does
not, and neither does a white ball in front of a sunlit window.

Make the target the brightest thing the camera can see, or the darkest, and
keep the background plain.

## Reading a policy

`python -m microbot show runs/follow` prints something like this:

```
glimpse + affine, 50 parameters, 16 inputs, 2 outputs, frame 160x120
glimpse locations (x, y) in pixels, stack 2:
  g0: ( 126.8,   65.4)
  g1: (  40.1,   23.2)
  ...
motor 0: tanh(W . z + +0.055), W as rows x cols =
[[ 1.931  0.659 -0.35  -2.297 -0.476 -1.82  -6.222  1.771]
 [ 5.686 -2.158  0.279  0.342 -0.149 -2.106 -2.251  3.029]]
```

- `g0` to `g7` are the points the robot looks at. (0, 0) is the top left
  corner of the picture and (159, 119) the bottom right.
- `motor 0` is the left wheel and `motor 1` the right.
- Each row of `W` is one picture in the stack, oldest first. Each column is
  one glimpse point. A large positive number means "when this point is bright,
  push this wheel forward". A large negative number means "when this point is
  bright, pull this wheel back".
- The number after `z +` is the bias: what the wheel does when every point
  reads zero.

So in the example, when point g6 was bright in the older picture, the left
wheel is pushed strongly backward (-6.222). That is the whole explanation of
that part of the robot's behavior. There is nothing hidden.

## Words used in this project

| Word | Meaning |
|---|---|
| policy | The formula that turns a picture into two wheel commands |
| encoder | The first half of the policy: picture to a short list of numbers |
| head | The second half: that list to wheel commands |
| parameters | The numbers inside the policy |
| genome | All the parameters of one policy, as one list |
| fitness | The score a genome gets for an episode or a set of episodes |
| episode | One trial run, ten seconds by default |
| generation | One round of scoring a batch of genomes and making the next batch |
| population | The batch of genomes in a generation |
| held-out | Episodes that were not used during evolution, used for the final score |
| run | One evolution from start to finish, saved in one folder |
| control period | Time between two decisions of the robot, 100 ms by default |
| blob | The file format a policy is packed into when it is sent to the robot |
