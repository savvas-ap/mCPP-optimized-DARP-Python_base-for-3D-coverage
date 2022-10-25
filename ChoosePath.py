"""
                                        Single-Multi UAV Coverage Mission Planning
"""

"""
Created by emmarapt.
"""

import numpy as np
import os
import random
import argparse
import sys

sys.path.append('DARP')
from DARP.multiRobotPathPlanner import MultiRobotPathPlanner
from handleGeo.ConvCoords import ConvCoords
from nodesPlacementOptimization.Rotate import Rotate
from visualizeNEDPaths.visualizeNEDPaths import PlotNEDPaths
from handleGeo.GridPathsToNED import GridPathsToNED
from handleGeo import Dist
from real_world_parameter_parser import real_world  # Real World parameter parser
from darp_x_optuna import optimize


def initializeDARPGrid(randomInitPos, l, m, initialPos, megaNodes, theta, shiftX, shiftY, droneNo):
    DARPgrid = megaNodes[:, :, 2].astype(int)

    if randomInitPos:
        # Add drones in random initial positions
        c = 0
        while c < droneNo:
            # Initial positions of drones
            ind1 = random.randrange(0, l, 1)
            ind2 = random.randrange(0, m, 1)
            if DARPgrid[ind1][ind2] == 0:
                DARPgrid[ind1][ind2] = 2
                c += 1
    else:
        # Add drones in the closest mega-node
        i1 = 0
        i2 = 0

        # Convert initial positions from WGS84 to NED
        initPosNED = ConvCoords(geoCoords, geoObstacles).convWGS84ToNED(initialPos)

        # Rotate and shift initial positions
        rotate = Rotate()
        rotate.setTheta(theta)
        initialPosNED = rotate.rotatePolygon(initPosNED)
        for i in range(len(initialPos)):
            initialPosNED[i][0] += shiftX
            initialPosNED[i][1] += shiftY

        for i in range(len(initialPosNED)):
            minDist = sys.float_info.max
            for j in range(l):
                for k in range(m):
                    distance = Dist.euclidean(initialPosNED[i], [megaNodes[j][k][0], megaNodes[j][k][1]])
                    if distance < minDist and megaNodes[j][k][2] == 0:
                        minDist = distance
                        i1 = j
                        i2 = k

            DARPgrid[i1][i2] = 2
            megaNodes[i1][i2][2] = -1

    return DARPgrid


real_world_parameters = real_world()


####################################################################################################################
#                                  Run with optimal or random initial positions
####################################################################################################################
def run_experiment(optimal_init_pos, number_of_trials):
    # real_world_parameters = real_world()
    real_world_parameters.geo2cart()
    rows, cols, obstacles_positions = real_world_parameters.get_DARP_params()

    if optimal_init_pos:  # Runs with OPTUNA !!
        # Optuna optimization
        optimization = optimize(rows, cols, number_of_trials, False, [], obstacles_positions, False,
                                real_world_parameters.droneNo)

        optimization.optimize()

        FinalPaths = optimization.best_trial.best_case.paths
        initial_positions = optimization.best_trial.darp_instance.initial_positions

        NEDdata = GridPathsToNED(FinalPaths, initial_positions, real_world_parameters.droneNo,
                                 real_world_parameters.subNodes, real_world_parameters.rotate)

        # NEDdata = GridPathsToNED(optimal_init_pos, optimization, real_world_parameters.droneNo, real_world_parameters.subNodes, real_world_parameters.rotate)
        init_posNED = NEDdata.init_posGRIDToNED()

        # WaypointsNED are in the form of WaypointsNED[DroneNo][0]
        WaypointsNED = NEDdata.getWaypointsNED()


    else:  # Runs with random init pos !!

        # Put drones in initial positions (close to physical or random)
        randomInitPos = True

        count = 0
        while True:
            print("\n!!! DARP will run for random initial positions !!! ")
            grid = np.arange(0, rows * cols).reshape(rows, cols)

            DARPgrid = initializeDARPGrid(randomInitPos, rows, cols, real_world_parameters.initial_positions,
                                          real_world_parameters.megaNodes,
                                          real_world_parameters.theta, real_world_parameters.shiftX,
                                          real_world_parameters.shiftY,
                                          real_world_parameters.droneNo)

            positions_DARPgrid = np.where(DARPgrid == 2)

            positions_DARPgrid = np.asarray(positions_DARPgrid).T
            positions = []

            for elem in positions_DARPgrid:
                positions.append(grid[elem[0], elem[1]])

            poly = MultiRobotPathPlanner(rows, cols, real_world_parameters.notEqualPortions, positions,
                                         real_world_parameters.portions, obstacles_positions, False)
            count += 1

            if poly.DARP_success or count > 5:
                break

            print("\n!!! DARP will rerun for random initial positions !!! ")

        if count == 5:
            print("DARP did not manage to find a solution for the given configuration!")
            print("Try to alter one or more of:")
            print("- Scanning distance")
            print("- Number of drones")
            print("Given area")
            exit()
        else:

            FinalPaths = poly.best_case.paths
            initial_positions = poly.darp_instance.initial_positions

            NEDdata = GridPathsToNED(FinalPaths, initial_positions, real_world_parameters.droneNo,
                                     real_world_parameters.subNodes, real_world_parameters.rotate)
            # NEDdata = GridPathsToNED(optimal_init_pos, poly, real_world_parameters.droneNo,
            #                          real_world_parameters.subNodes, real_world_parameters.rotate)

            init_posNED = NEDdata.init_posGRIDToNED()
            WaypointsNED = NEDdata.getWaypointsNED()

    """ Visualize NED Paths """
    PlotNEDPaths(real_world_parameters.NED_Coords, real_world_parameters.obstNED, real_world_parameters.droneNo,
                 WaypointsNED, init_posNED, optimal_init_pos).plot()

    # Write Turn-WPs in WGS84
    file_name_WPs = "WPs.txt"
    completeName_WPs = os.path.join('', file_name_WPs)
    file_WPs = open(completeName_WPs, "w")

    """ WGS84 Waypoints """
    WGS84_Coords = [[] for _ in range(real_world_parameters.droneNo)]
    for i in range(real_world_parameters.droneNo):
        Waypoints_list_converter = [WaypointsNED[i]]
        WGS84_Coords[i].append(
            ConvCoords(real_world_parameters.geoCoords, real_world_parameters.geoObstacles).NEDToWGS84(
                Waypoints_list_converter))

        print("~ Number of Waypoints:", len(WGS84_Coords[i][0][0]), "~")
        file_WPs.write('Waypoints for Drone{}:'.format(i))
        file_WPs.write('\n')
        for j in range(len(WGS84_Coords[i])):
            for k in range(len(WGS84_Coords[i][j])):
                for l in range(len(WGS84_Coords[i][j][k])):
                    print(WGS84_Coords[i][j][k][l][0], ",", WGS84_Coords[i][j][k][l][1], ";")

                    file_WPs.write(''.join(
                        '{} {}'.format(WGS84_Coords[i][j][k][l][0],
                                       WGS84_Coords[i][j][k][l][1])))
                    file_WPs.write('\n')

        file_WPs.write('\n')


if __name__ == '__main__':
    run_experiment(real_world_parameters.optimal_init_pos, real_world_parameters.number_of_trials)
