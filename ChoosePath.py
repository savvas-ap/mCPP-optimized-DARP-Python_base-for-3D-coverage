"""
                                        Single-Multi UAV Coverage Mission Planning
"""

import math
import numpy as np
import os
import time
import random
import matplotlib as plt
import optuna
from optuna.samplers import TPESampler
import sys

from DARP.multiRobotPathPlanner import MultiRobotPathPlanner
from DARP.DARPinPoly import DARPinPoly
from handleGeo.ConvCoords import ConvCoords
from handleGeo.NodesInPoly import NodesInPoly
from nodesPlacementOptimization.SimulatedAnnealing import SimulatedAnnealing
from nodesPlacementOptimization.Rotate import Rotate
from ConnectComponent import ConnectComponent
from optuna.structs import TrialPruned
from visualizeNEDPaths.visualizeNEDPaths import PlotNEDPaths
from handleGeo.GridPathsToNED import GridPathsToNED
from handleGeo import Dist
sys.path.append('DARP')


class optimize():
    def __init__(self, rows, cols, MaxIter, CCvariation, randomLevel, dcells, importance, nep, portions,
                 obstacles_positions, vis, num_drones, DarpGrid):

        self.DarpGrid = DarpGrid
        # DARP Parameters
        self.number_of_drones = num_drones
        self.cols = cols
        self.rows = rows
        self.rows = rows
        self.MaxIter = MaxIter
        self.CCvariation = CCvariation
        self.randomLevel = randomLevel
        self.dcells = dcells
        self.importance = importance
        self.nep = nep
        self.portions = portions
        self.obstacles_positions = obstacles_positions
        self.obstacles_coords = obstacles_positions
        self.vis = vis
        # Optimization Parameters
        self.samplers = [optuna.samplers.TPESampler()]
        # optuna.integration.BoTorchSampler(),
        # optuna.samplers.CmaEsSampler()]
        self.number_of_trials = 50
        self.results = []
        self.all_instances = []

    def optimize(self):

        for sampler in self.samplers:
            study = optuna.create_study(
                study_name="study",
                directions=["minimize"],
                sampler=sampler,
                pruner=optuna.pruners.MedianPruner()
            )
            study.optimize(self.objective, n_trials=self.number_of_trials)
            self.results.append(study)

        for result in self.results:
            best_avg = sys.maxsize
            for t in result.best_trials:
                if self.all_instances[t.number].best_case.avg < best_avg:
                    best_avg = self.all_instances[t.number].best_case.avg
                    self.best_trial = self.all_instances[t.number]

    def objective(self, trial):
        positions = []

        for i in range(self.number_of_drones):
            positions.append(trial.suggest_int(f"p{i}", 0, self.rows * self.cols - 1))

        if len(positions) != len(set(positions)):
            self.all_instances.append("Pruned")
            raise TrialPruned()

        for obstacle in self.obstacles_positions:
            for p in positions:
                if p == obstacle:
                    self.all_instances.append("Pruned")
                    raise TrialPruned()

        multiRobotPathPlanner_instance = MultiRobotPathPlanner(self.rows, self.cols, self.nep, positions, self.portions,
                                                               self.obstacles_coords, self.vis, self.DarpGrid)
        self.all_instances.append(multiRobotPathPlanner_instance)

        if not multiRobotPathPlanner_instance.DARP_success:
            raise TrialPruned()
        else:
            return max(multiRobotPathPlanner_instance.best_case.turns)

    def export_results(self):
        counter = 1
        for result in self.results:
            print(f"Study{counter}")
            print("Number of finished trials: ", len(result.trials))

            if self.obstacles_positions == []:
                obs_flag = "No_obstacles"
            else:
                obs_flag = "With_obstacles"

            if not os.path.exists(
                    f'x = {self.rows}, y = {self.cols}, num_drones = {self.number_of_drones}, obstacles = {obs_flag}'):
                os.mkdir(
                    f'x = {self.rows}, y = {self.cols}, num_drones = {self.number_of_drones}, obstacles = {obs_flag}')

            best_avg = sys.maxsize
            for t in result.best_trials:
                print(f"Best trial: {t.number}")
                print(f'Best value: {t.values[0]}')
                print(f"Best Average: {self.all_instances[t.number].best_case.avg}")
                print(f'Best param: {t.params}')

                with open(
                        f'x = {self.rows}, y = {self.cols}, num_drones = {self.number_of_drones}, obstacles = {obs_flag}/{result.sampler}.txt',
                        "a") as f1:
                    f1.write(f"Best trial: %s \nBest value: %s \nBest param: %s \nBest_avg: %s\n" % (
                        t.number, t.values[0], t.params, self.all_instances[t.number].best_case.avg))
                    f1.close()

            params = []
            for param in result.trials[0].params.items():
                params.append(param[0])

            optuna.visualization.plot_contour(result, params=params)

            all_results = dict()
            for i in range(len(result.trials)):
                temp_all_results = list()
                for index, value in result.trials[i].params.items():
                    temp_all_results.append(value)

                temp_all_results = tuple(temp_all_results)

                if result.trials[i].values != None:
                    all_results[temp_all_results] = result.trials[i].values[0]
                else:
                    all_results[temp_all_results] = None

            with open(
                    f'x = {self.rows}, y = {self.cols}, num_drones = {self.number_of_drones}, obstacles = {obs_flag}/all_results.txt',
                    "a") as f1:
                f1.write(f'Sampler:{result.sampler}\n')

                for pos, res in all_results.items():
                    f1.write(f'{pos}, {res}\n')

                f1.close()

            fig = optuna.visualization.plot_contour(result, params=params)
            fig.write_image(
                f'x = {self.rows}, y = {self.cols}, num_drones = {self.number_of_drones}, obstacles = {obs_flag}/{result.sampler}_contour.png')

            counter += 1


def initializeDARPGrid(randomInitPos, l, m, initialPos, megaNodes, theta, shiftX,
                       shiftY):
    if randomInitPos:

        # Add drones in random initial positions
        c = 0
        while c < droneNo:
            # Initial positions of drones
            ind1 = random.randrange(0, l, 1)

            # i1 = ind1.nextInt(l)
            ind2 = random.randrange(0, m, 1)

            # i2 = ind2.nextInt(m)
            if DARPgrid[ind1][ind2] == 0:
                DARPgrid[ind1][ind2] = 2
                c += 1

    else:

        # Add drones in the closest mega-node
        i1 = 0
        i2 = 0

        # Convert initial positions from WGS84 to NED
        initPosNED = ConvCoords(geoCoords, geoObstacles).convWGS84ToNED(initialPos)

        # Rotate and shift intial positions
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


if __name__ == '__main__':

    """ DEFINE THE DRONE'S SPECS """

    # # Phantom 4 pro Image Sensor specs
    # HFOV = 73.4
    # hRes = 5472
    # ImageWidth = 5472
    # ImageHeight = 3648
    # SensorWidth = 13.2
    # SensorHeight = 8
    # FocalLength = 8.8

    # RedEdge-M Image Sensor specs
    HFOV = 46
    hRes = 1280
    ImageWidth = 1280
    ImageHeight = 960
    SensorWidth = 13.2
    SensorHeight = 8
    FocalLength = 5.4


    def GSD(altitude):
        return ((2 * altitude * getTanFromDegrees(HFOV / 2)) / hRes) * 100


    def getTanFromDegrees(degrees):
        return math.tan(degrees * math.pi / 180)


    def covered(altitude):
        return 2 * altitude * getTanFromDegrees(HFOV / 2)


    def GSDh(altitude):
        return ((altitude * 100) * (SensorHeight / 10)) / ((FocalLength / 10) * ImageHeight)


    def GSDw(altitude):
        return ((altitude * 100) * (SensorWidth / 10)) / ((FocalLength / 10) * ImageWidth)


    """ ---------------------------------------  PARAMETERS ---------------------------------------------------------"""
    geoCoords = []
    geoObstacles = []

    import json

    file = open('inputVariables_choosepath.json')
    # file = open('inputVariables.json')
    data = json.load(file)

    for i in data['polygon']:
        geoCoords.append([i.get("lat"), i.get("long")])

    if len(data['obstacles']) > 0:
        geoObstacles = [[] for _ in range(len(data['obstacles']))]
        for i in range(len(data['obstacles'])):

            for j in data['obstacles'][i]:
                geoObstacles[i].append([j.get("lat"), j.get("long")])

    altitude = data['altitude']
    sidelap = data['sidelap']
    # frontlap = data['frontlap']

    scanDist = float("{:.2f}".format(covered(altitude) * (1 - sidelap / 100)))
    print("Scanning Distance:", scanDist)

    droneNo = data['droneNo']
    portions = data['rPortions']
    pathsStrictlyInPoly = data['pathsStrictlyInPoly']
    optimal_init_pos = data['OptimalInitPos']

    randomInitPos = False  # If false define in WGS84 the initialPos of the drones
    notEqualPortions = True
    initial_positions = []
    for i in data['initialPos']:
        initial_positions.append([i.get("lat"), i.get("long")])

    """ ----------------------------------------- End of parameters ------------------------------------------------ """

    # Convert geographical to local cartesian coordinates
    NED_Coords = ConvCoords(geoCoords, geoObstacles).polygonWGS84ToNED()
    cartUnrotated = NED_Coords

    if len(geoObstacles) > 0:
        obstNED = ConvCoords(geoCoords, geoObstacles).obstaclesToNED()
    else:
        obstNED = []

    # Rotation and shift optimization (SimulatedAnnealing)
    start = time.time()
    optimalParameters = SimulatedAnnealing()
    optimalParameters.run(cartUnrotated, obstNED, scanDist)
    rotate = Rotate()
    theta = optimalParameters.getOptimalTheta()
    shiftX = optimalParameters.getOptimalShiftX()
    shiftY = optimalParameters.getOptimalShiftY()
    rotate.setTheta(theta)
    cart = rotate.rotatePolygon(cartUnrotated)

    cartObst = [[] for _ in range(len(obstNED))]

    for i in range(len(obstNED)):
        cartObst[i] = rotate.rotatePolygon(obstNED[i])

    print("Time needed to find the optimal solution: ", time.time() - start)
    print(
        " - Optimal theta: ", theta, "\n - Optimal shift in X axis: ", shiftX, "\n - Optimal shift in Y axis: ", shiftY,
        "\n")

    # Build grid for paths
    NodesInPoly_var = NodesInPoly(cart, cartObst, scanDist=scanDist,
                                  pathsStrictlyInPoly=pathsStrictlyInPoly,
                                  hideInfo=False, shiftX=shiftX, shiftY=shiftY)

    megaNodesIn = NodesInPoly_var.getMegaNodesInCount()

    megaNodes = NodesInPoly_var.getMegaNodes()

    subNodes = NodesInPoly_var.getSubNodes()

    print("User's defined polygon area: ",
          NodesInPoly_var.getPolygonArea(), " square meters\n")

    # Cases that cannot run
    if megaNodesIn < 1:
        print(
            "\n\n !!! The defined area is too small to fit path for the asked scanning density!" + " Try again a larger area or a smaller scanning density !!! \n\n")
    elif megaNodesIn < droneNo:
        print(
            "\n\n !!! Not enough space to have at least minimum length paths for every drone !!!\n" + "With this configuration you can deploy " + megaNodesIn + " drones at most\n" + "    Number of drones automatically changed to " + megaNodesIn + " in order to have a solution\n" + "\n   If you are not satisfied with the solution you could try to rerun for:\n   - Larger area\n   - Smaller scanning distance\n\n")
        droneNo = megaNodesIn

    # DARP parameters (line 107 at DARPinPOLY.java)
    l = len(megaNodes)
    m = len(megaNodes[0])

    """ In DARPgrid 0 stands for free space 
        1 stands for Obstacle
        2 stands for Drone
    """
    DARPgrid = megaNodes[:, :, 2].astype(int)

    """ ADDON for DARP_initial_positions module """
    grid = np.arange(0, l * m).reshape(l, m)
    # print(grid)
    # obs_pos_to_grid = [(ix, iy) for ix, row in enumerate(DARPgrid) for iy, i in enumerate(row) if i == 1]  # find obstacles position into the grid
    obs_pos_to_grid = np.where(DARPgrid == 1)
    obs_pos_to_grid = np.asarray(obs_pos_to_grid).T
    obs_pos = []
    for elem in obs_pos_to_grid:
        obs_pos.append(grid[elem[0], elem[1]])

    rows = l
    cols = m

    # Check for grid connectivity (?)
    G2G = ConnectComponent()
    connectivityTest = np.abs(DARPgrid - 1)
    G2G.compactLabeling(connectivityTest, m, l, True)
    if G2G.getMaxLabel() > 1:
        print("\n\n !!! The environment grid MUST not have unreachable and/or closed shape regions !!! \n\n")
        exit()

    # Parameters to run DARP
    MaxIter = 80000
    CCvariation = 0.01
    randomLevel = 0.0001
    dcells = 2
    importance = False

    ####################################################################################################################
    #                                  Run with optimal or random initial positions
    ####################################################################################################################

    if optimal_init_pos:  # Runs with OPTUNA !!
        # Optuna optimization
        optimization = optimize(rows, cols, MaxIter, CCvariation, randomLevel, dcells, importance, notEqualPortions,
                                portions,
                                obs_pos, False, droneNo, DARPgrid)

        optimization.optimize()

        NEDdata = GridPathsToNED(optimization, droneNo, subNodes, rotate)
        init_posNED = NEDdata.init_posGRIDToNED()
        """ WaypointsNED are in the form of WaypointsNED[DroneNo][0]"""
        WaypointsNED = NEDdata.getWaypointsNED()
        # print("Initial positions", init_posNED)
        # print("Waypoints", WaypointsNED)


    else:  # Runs with random init pos !!

        # Put drones in initial positions (close to physical or random)

        DARPgrid = initializeDARPGrid(randomInitPos, l, m, initial_positions, megaNodes, theta, shiftX,
                                      shiftY)
        positions_DARPgrid = np.where(DARPgrid == 2)

        positions_DARPgrid = np.asarray(positions_DARPgrid).T
        positions = []
        for elem in positions_DARPgrid:
            positions.append(grid[elem[0], elem[1]])

        poly = DARPinPoly(rows, cols, DARPgrid, notEqualPortions, positions, portions, obs_pos, False, megaNodes,
                          subNodes,
                          randomInitPos, initial_positions, theta, shiftX, shiftY, initializeDARPGrid, rotate)

        init_posNED = []  # parse empty list to plot
        """ WaypointsNED are in the form of WaypointsNED[DroneNo][0]"""
        WaypointsNED = poly.getWaypointsNED()

    """ Visualize NED Paths """
    PlotNEDPaths(cartUnrotated, obstNED, droneNo, WaypointsNED, init_posNED, optimal_init_pos).plot()

    # Write Turn-WPs in WGS84
    file_name_WPs = "WPs.txt"
    completeName_WPs = os.path.join('', file_name_WPs)
    file_WPs = open(completeName_WPs, "w")

    """ WGS84 Waypoints """
    WGS84_Coords = [[] for _ in range(droneNo)]
    for i in range(droneNo):
        WGS84_Coords[i].append(ConvCoords(geoCoords, geoObstacles).NEDToWGS84(WaypointsNED[i]))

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

#     """
# ########################################################################################################################
#     ----------------------------------------------  AirSim -------------------------------------------------------------
# ########################################################################################################################
#     """
#     # connect to the AirSim simulator
#     import airsim
#
#     # connect to Drone client
#     client = airsim.MultirotorClient()
#     client.confirmConnection()
#
#     # enable Drone1 - default drone when opening AirSim
#     client.enableApiControl(True, "Drone1")
#     client.armDisarm(True, "Drone1")
#
#     # add the corresponding drones
#     for i in range(droneNo - 1):
#         done = client.simAddVehicle(vehicle_name="Drone{}".format(i + 2), vehicle_type="simpleflight",
#                                     pose=airsim.Pose(airsim.Vector3r(1 + i, 0, 0),
#                                                      airsim.Quaternionr(0, 0, 0, 0)))
#
#         client.enableApiControl(True, "Drone{}".format(i + 2))
#         client.armDisarm(True, "Drone{}".format(i + 2))
#
#     z = - altitude
#     # store waypoints to list
#     path_drone = [[] for _ in range(droneNo)]
#     init_pos_drone = []
#
#     # ------------------ Read path from mCPP ---------------------------------------------------------------------------
#
#     for i in range(droneNo):
#         init_pos_drone.append(airsim.Vector3r(init_posNED[i][0], init_posNED[i][1], -altitude))
#         for j in range(len(WaypointsNED[i][0])):
#             # path_No1.append(airsim.Vector3r(WaypointsNED[0][0][i][0] - 120, WaypointsNED[0][0][i][1] - 70, z))
#             path_drone[i].append(airsim.Vector3r(WaypointsNED[i][0][j][0], WaypointsNED[i][0][j][1], z))
#
#     # # Visualize waypoints
#     # For Drone1
#     """ Press T for path visualization"""
#     client.simPlotPoints(points=init_pos_drone, size=50, is_persistent=True)
#     client.simPlotLineStrip(points=path_drone[0], color_rgba=[1.0, 2.0, 0, 0], thickness=30, is_persistent=True)
#     client.simPlotLineStrip(points=path_drone[1], color_rgba=[1.0, -1.0, 1, 1], thickness=30, is_persistent=True)
#     client.simPlotLineStrip(points=path_drone[2], color_rgba=[1, 0, 0, 1], thickness=30, is_persistent=True)
#     # for i in range(droneNo):
#     #     print(i)
#     #     client.simPlotLineStrip(points=path_drone[i], color_rgba=[1.0, i - 2.0, i - 0, i], thickness=30, is_persistent=True)
#
#     airsim.wait_key('Press any key to takeoff')
#     for i in range(droneNo):
#         f1 = client.takeoffAsync(vehicle_name="Drone{}".format(i + 1)).join()
#
#     print("make sure we are hovering at {} meters...".format(-z))
#     for i in range(droneNo):
#         hovering = client.moveToZAsync(z, 5, vehicle_name='Drone{}'.format(i + 1)).join()
#
#     # send missions to drones
#     for i in range(droneNo):
#         mission = client.moveOnPathAsync(path_drone[i], 3, 500, airsim.DrivetrainType.ForwardOnly,
#                                          airsim.YawMode(False, 0), 3 + 3 / 2, vehicle_name='Drone{}'.format(i + 1))
#
#     # END
#     airsim.wait_key('Press any key to reset to original state')
#     for i in range(droneNo):
#         client.armDisarm(False, "Drone{}".format(i + 1))
#         client.reset()
#
#         # that's enough fun for now. let's quit cleanly
#         client.enableApiControl(False, "Drone{}".format(i + 1))
