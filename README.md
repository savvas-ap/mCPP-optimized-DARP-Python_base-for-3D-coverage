# Cooperative Multi-UAV Coverage Mission Planning Platform for Remote Sensing Applications

## Motivation

This project deals with the path planning problem of a team of mobile robots, in order to cover an area of interest, with prior-defined obstacles.

DARP algorithm divides the terrain into a number of equal areas each corresponding to a specific robot, so as to guarantee complete coverage, non-backtracking solution, minimum coverage path, while at the same time does not need any preparatory stage.

### But how does this algorithm work?

In essence, the DARP algorithm follows a cyclic coordinate descent optimization scheme updating each robots’ territory separately but towards achieving the overall mCPP objectives.

<p align="center">
  <img width="550" height="300" src="images/DARP.png">
</p>


After the desired area division is achieved, we use Spanning Tree Coverage algorithm to produce the optimal path for each robot, in order to achieve full coverage of the area of interest.



<p align="center">
  <img width="650" height="400" src="images/STC.png">
</p>


## Requirements

This project was created using:

* Python version >= 3.6.14
* OpenCV version >= 4.5.2.54
* Pygame version >= 2.0.1
* Scipy version >= 1.7.1

## Installation and Running

* To install the application, use:
```
git clone https://github.com/emmarapt/mCPP-optimized-DARP-Python.git
```

* To run the application, use:

```
python3 darpinPoly.py
```

## Usage 

To modify the inputs, use inputVariables_choosepath.json.

# Results

Using a 20*20 Grid area, three robots with initial positions 10, 55 and 174 and Equal portions of the Grid shared between the robots, we obtained the following results:

## Assignment Matrix

<p align="center">
  <img width="550" height="550" src="images/DARP.gif">
</p>

## STC paths for each robot, ensuring complete area coverage
  
### Mode = 0 (connection on bottom between the side of the branches of the MST)

<p align="center">
  <img width="550" height="550" src="images/mode0.png">
</p>

### Mode = 1 (connection on top between the side of the branches of the MST)

<p align="center">
  <img width="550" height="550" src="images/mode1.png">
</p>

### Mode = 2 (connection on right between the side of the branches of the MST)

<p align="center">
  <img width="550" height="550" src="images/mode2.png">
</p>

### Mode = 3 (connection on left between the side of the branches of the MST)

<p align="center">
  <img width="550" height="550" src="images/mode3.png">
</p>

# Extra Material

Paper: [Zenodo](https://zenodo.org/record/2591050#.YTCvBVtRVH6)

Medium: [Medium](https://medium.com/@athanasios.kapoutsis/darp-divide-areas-algorithm-for-optimal-multi-robot-coverage-path-planning-2fed77b990a3)

GitHub repositories: [Java](https://github.com/athakapo/DARP)

GUI demo: [YouTube](https://www.youtube.com/watch?v=LrGfvma41Ak)

ROS integration: [Wiki](http://wiki.ros.org/area_division)



