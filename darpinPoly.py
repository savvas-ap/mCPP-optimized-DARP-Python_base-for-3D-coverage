from darp import DARP
import numpy as np
from kruskal import Kruskal
from CalculateTrajectories import CalculateTrajectories
from Visualization import visualize_paths
import sys
import random
import argparse
from turns import turns
from pprint import pprint
from handleGeo.ConvCoords import ConvCoords
from handleGeo.NodesInPoly import NodesInPoly
from nodesPlacementOptimization.SimulatedAnnealing import SimulatedAnnealing
from nodesPlacementOptimization.Rotate import Rotate
from ConnectComponent import ConnectComponent
import time
import xml.etree.cElementTree as ET
import math

from handleGeo import Dist
from PathVisualization.PathVisualization import Plot


class DARPinPoly(DARP):

	def __init__(self, nx, ny, DARPgrid, MaxIter, CCvariation, randomLevel, dcells, importance, notEqualPortions,
				 portions):
		DARP.__init__(self, nx, ny, DARPgrid, MaxIter, CCvariation, randomLevel, dcells, importance, notEqualPortions,
					  portions)

		# if not self.success:
		#     print("DARP did not manage to find a solution for the given configuration!")
		#     sys.exit(0)

		# Check if DARP could find a solution - if not --> rerun for random initial positions
		# success, DARPAssignmentMatrix = poly.update()

		if self.success:
			print(" ~ DARP finished with success ~ ")
			self.A = self.A
		else:
			count = 0
			while self.success is False and count < 5:
				count += 1
				print("\n!!! DARP will rerun for random initial positions !!! ")
				DARPgrid = np.zeros((nx, ny))
				for i in range(nx):
					for j in range(ny):
						DARPgrid[i][j] = int(megaNodes[i][j][2])

				DARPgrid = initializeDARPGrid(randomInitPos, nx, ny, initial_positions, megaNodes, theta, shiftX,
											  shiftY)
				problem = DARP(rows, cols, DARPgrid, MaxIter, CCvariation, randomLevel, dcells, importance,
							   notEqualPortions,
							   portions)
				problem.construct_Assignment_Matrix()
				self.A = problem.getAssignmentMatrix()

			# self.success, DARPAssignmentMatrix = poly.update()
			if count == 5:
				print(
					"DARP did not manage to find a solution for the given configuration!\n Try to alter one or more of:" +
					"\n  - Scanning distance\n  - Number of drones \n  - Given area\n\n")
				exit()

		# // Calculate paths for all drones, for all modes (see below) and keep the paths with the minimum turns
		allDirectionsWaypoints = [[[] for _ in range(4)] for _ in range(droneNo)]

		mode_to_drone_turns = dict()

		for mode in range(4):
			MSTs = self.calculateMSTs(self.BinaryRobotRegions, self.droneNo, self.rows, self.cols, mode)
			AllRealPaths = []
			for r in range(self.droneNo):
				ct = CalculateTrajectories(self.rows, self.cols, MSTs[r])
				ct.initializeGraph(self.CalcRealBinaryReg(self.BinaryRobotRegions[r], self.rows, self.cols), True)
				ct.RemoveTheAppropriateEdges()
				ct.CalculatePathsSequence(4 * self.init_robot_pos[r][0] * self.cols + 2 * self.init_robot_pos[r][1])
				AllRealPaths.append(ct.PathSequence)

			TypesOfLines = np.zeros((self.rows * 2, self.cols * 2, 2))
			for r in range(self.droneNo):
				flag = False
				for connection in AllRealPaths[r]:
					if flag:
						if TypesOfLines[connection[0]][connection[1]][0] == 0:
							indxadd1 = 0
						else:
							indxadd1 = 1

						if TypesOfLines[connection[2]][connection[3]][0] == 0 and flag:
							indxadd2 = 0
						else:
							indxadd2 = 1
					else:
						if not (TypesOfLines[connection[0]][connection[1]][0] == 0):
							indxadd1 = 0
						else:
							indxadd1 = 1
						if not (TypesOfLines[connection[2]][connection[3]][0] == 0 and flag):
							indxadd2 = 0
						else:
							indxadd2 = 1

					flag = True
					if connection[0] == connection[2]:
						if connection[1] > connection[3]:
							TypesOfLines[connection[0]][connection[1]][indxadd1] = 2
							TypesOfLines[connection[2]][connection[3]][indxadd2] = 3
						else:
							TypesOfLines[connection[0]][connection[1]][indxadd1] = 3
							TypesOfLines[connection[2]][connection[3]][indxadd2] = 2

					else:
						if connection[0] > connection[2]:
							TypesOfLines[connection[0]][connection[1]][indxadd1] = 1
							TypesOfLines[connection[2]][connection[3]][indxadd2] = 4
						else:
							TypesOfLines[connection[0]][connection[1]][indxadd1] = 4
							TypesOfLines[connection[2]][connection[3]][indxadd2] = 1

			# // Clockwise path
			for i in range(len(TypesOfLines)):
				for j in range(len(TypesOfLines[0])):
					subNodes[i][j][2] = TypesOfLines[i][j][0]

			# // From TypesOfLines to lists of waypoints
			subCellsAssignment = np.zeros((2 * self.rows, 2 * self.cols))
			for i in range(self.rows):
				for j in range(self.cols):
					subCellsAssignment[2 * i][2 * j] = self.A[i][j]
					subCellsAssignment[2 * i + 1][2 * j] = self.A[i][j]
					subCellsAssignment[2 * i][2 * j + 1] = self.A[i][j]
					subCellsAssignment[2 * i + 1][2 * j + 1] = self.A[i][j]

			drone_turns = turns(AllRealPaths)
			drone_turns.count_turns()
			mode_to_drone_turns[mode] = drone_turns

			for k in range(droneNo):
				iWaypoints = []
				xInit = 2 * self.init_robot_pos[k][0]
				yInit = 2 * self.init_robot_pos[k][1]

				i = xInit
				j = yInit

				iWaypoints.append([subNodes[xInit][yInit][0], subNodes[xInit][yInit][1]])
				condition = True
				while condition:

					prevState = subNodes[i][j][2]

					if subNodes[i][j][2] == 1.0:
						i -= 1
					elif subNodes[i][j][2] == 2.0:
						j -= 1
					elif subNodes[i][j][2] == 3.0:
						j += 1
					elif subNodes[i][j][2] == 4.0:
						i += 1

					if prevState != subNodes[i][j][2] or (
							subNodes[i][j][0] == iWaypoints[0][0] and subNodes[i][j][1] == iWaypoints[0][1]):
						iWaypoints.append([subNodes[i][j][0], subNodes[i][j][1]])

					condition = not (i == xInit and j == yInit)
				WP = rotate.rotateBackWaypoints(iWaypoints)

				# WP.append(iWaypoints)
				allDirectionsWaypoints[k][mode].append(WP)

		# image = visualize_paths(AllRealPaths, subCellsAssignment, self.droneNo, self.color)
		# image.visualize_paths(mode)

		print("\nResults:\n")
		for mode, val in mode_to_drone_turns.items():
			print(mode, val)

		missionWaypointsNED = [[] for _ in range(droneNo)]
		# // Keep orientation with less turns
		for i in range(droneNo):
			ind = 0
			min = len(allDirectionsWaypoints[i][0][0])
			for j in range(1, 4):
				if len(allDirectionsWaypoints[i][j][0]) < min:
					min = len(allDirectionsWaypoints[i][j][0])
					ind = j
			missionWaypointsNED[i].append(allDirectionsWaypoints[i][ind][0])

		# for i in range(droneNo):
		#     print("NED_Coords:", len(missionWaypointsNED[i][0]))

		WGS84_Coords = [[] for _ in range(droneNo)]
		for i in range(droneNo):
			WGS84_Coords[i].append(ConvCoords(geoCoords, geoObstacles).NEDToWGS84(missionWaypointsNED[i]))

			print("~ Number of Waypoints:", len(WGS84_Coords[i][0][0]), "~")

			# For Geoplaner

			root = ET.Element("gpx", version="1.1", creator="http://www.geoplaner.com",
							  xmlns="http://www.topografix.com/GPX/1/1",
							  schemaLocation="http://www.topografix.com/GPX/1/1 http://www.topografix.com/GPX/1/1/gpx.xsd")
			rte = ET.SubElement(root, "rte")

			ET.SubElement(rte, "name").text = "Route1"
			for j in range(len(WGS84_Coords[i])):
				for k in range(len(WGS84_Coords[i][j])):
					for l in range(len(WGS84_Coords[i][j][k])):
						print(WGS84_Coords[i][j][k][l][0], ",", WGS84_Coords[i][j][k][l][1], ";")

						elem = ET.SubElement(rte, "rtept", lat=str(WGS84_Coords[i][j][k][l][0]),
											 lon=str(WGS84_Coords[i][j][k][l][1]))
						ET.SubElement(elem, "ele").text = "WP" + str(l)
						ET.SubElement(elem, "name").text = "WP" + str(l)

					tree = ET.ElementTree(root)
					tree.write("pathFollowinginGeo" + str(i + 1) + ".gpx", xml_declaration="1.0", encoding="UTF-8")
			print("\n")

		""" PATH VISUALIZATION """
		Plot(cartUnrotated, cartObst, droneNo, missionWaypointsNED).plot()

	def CalcRealBinaryReg(self, BinaryRobotRegion, rows, cols):
		temp = np.zeros((2 * rows, 2 * cols))
		RealBinaryRobotRegion = np.zeros((2 * rows, 2 * cols), dtype=bool)
		for i in range(2 * rows):
			for j in range(2 * cols):
				temp[i, j] = BinaryRobotRegion[(int(i / 2))][(int(j / 2))]
				if temp[i, j] == 0:
					RealBinaryRobotRegion[i, j] = False
				else:
					RealBinaryRobotRegion[i, j] = True

		return RealBinaryRobotRegion

	def calculateMSTs(self, BinaryRobotRegions, droneNo, rows, cols, mode):
		MSTs = []
		for r in range(self.droneNo):
			k = Kruskal(rows, cols)
			k.initializeGraph(self.BinaryRobotRegions[r, :, :], True, mode)
			k.performKruskal()
			MSTs.append(k.mst)
		return MSTs


if __name__ == '__main__':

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


	""" ---------------------------------- created by Alice - runs with arguments ------------------------------------"""
	"""
	argparser = argparse.ArgumentParser(
		description=__doc__)
	argparser.add_argument(
		'-grid',
		default=(10, 10),
		type=int,
		nargs=2,
		help='Dimensions of the Grid (default: (10, 10))')
	argparser.add_argument(
		'-obs_pos',
		default=[5, 6, 7],
		nargs='*',
		type=int,
		help='Dimensions of the Grid (default: (10, 10))')
	argparser.add_argument(
		'-in_pos',
		default=[1, 3, 9],
		nargs='*',
		type=int,
		help='Initial Positions of the robots (default: (1, 3, 9))')
	argparser.add_argument(
		'-nep',
		action='store_true',
		help='Not Equal Portions shared between the Robots in the Grid (default: False)')
	argparser.add_argument(
		'-portions',
		default=[0.2, 0.3, 0.5],
		nargs='*',
		type=float,
		help='Portion for each Robot in the Grid (default: (0.2, 0.7, 0.1))')
	args = argparser.parse_args()

	
    rows, cols = args.grid

    cell = 0
    obstacles_positions = []
    initial_positions = []
    for row in range(rows):
        for col in range(cols):
            cell += 1
            for obstacle in args.obs_pos:
                if cell == obstacle:
                    obstacles_positions.append((row, col))
            for position in args.in_pos:
                if cell == position:
                    initial_positions.append((row, col))

    portions = []
    if args.nep:
        for portion in args.portions:
            portions.append(portion)
    else:
        for drone in range(len(initial_positions)):
            portions.append(1 / len(initial_positions))

    if len(initial_positions) != len(portions):
        print("Portions should be defined for each drone")
        sys.exit(4)

    s = sum(portions)
    if abs(s - 1) >= 0.0001:
        print("Sum of portions should be equal to 1.")
        sys.exit(1)

    for position in initial_positions:
        if (position[0] < 0 or position[0] >= rows) or (position[1] < 0 or position[1] >= cols):
            print("Initial positions should be inside the Grid.")
            sys.exit(2)
        for obstacle in obstacles_positions:
            if position[0] == obstacle[0] and position[1] == obstacle[1]:
                print("Initial positions should not be on obstacles")
                sys.exit(3)

    for obstacle in obstacles_positions:
        if (obstacle[0] < 0 or obstacle[0] >= rows) or (obstacle[1] < 0 or obstacle[1] >= cols):
            print("Obstacles should be inside the Grid.")
            sys.exit(3)

    MaxIter = 80000
    CCvariation = 0.01
    randomLevel = 0.0001
    dcells = 2
    importance = False

    print("\nInitial Conditions Defined:")
    print("Grid Dimensions:", rows, cols)
    print("Robot Number:", len(initial_positions))
    print("Initial Robots' positions", initial_positions)
    print("Portions for each Robot:", portions, "\n")
    """

	""" ---------------------------------- created by emmarapt - runs with json ------------------------------------------------------"""

	# Phantom 4 pro Image Sensor specs
	HFOV = 73.4
	hRes = 5472
	ImageWidth = 5472
	ImageHeight = 3648
	SensorWidth = 13.2
	SensorHeight = 8
	FocalLength = 8.8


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

	scanDist = float("{:.2f}".format(covered(altitude) * (1 - sidelap / 100)))
	print("Scanning Distance:", scanDist)
	# print("GSD:", float("{:.2f}".format(GSD(altitude)))) # same
	print("GSD:", float("{:.2f}".format(max(GSDh(altitude), GSDw(altitude)))))

	droneNo = data['droneNo']
	portions = data['rPortions']
	pathsStrictlyInPoly = data['pathsStrictlyInPoly']
	notEqualPortions = True
	randomInitPos = False  # If false define in WGS84 the initialPos of the drones

	initial_positions = []
	for i in data['initialPos']:
		initial_positions.append([i.get("lat"), i.get("long")])

	# Convert geographical to local cartesian coordinates
	NED_Coords = ConvCoords(geoCoords, geoObstacles).polygonWGS84ToNED()
	cartUnrotated = NED_Coords

	if len(geoObstacles) > 0:
		obstNED = ConvCoords(geoCoords, geoObstacles).obstaclesToNED()
	else:
		obstNED = []

	""" ----------------------------------------- End of parameters ------------------------------------------------ """

	# Rotation and shift optimization
	start = time.time()
	optimalParameters = SimulatedAnnealing()  # TODO: Check SimulatedAnnealing - Takes too long

	""" Debug for computational time """
	#import cProfile
	#cProfile.run('optimalParameters.run(cartUnrotated, obstNED, scanDist)', sort='tottime', )
	#exit()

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

	# DARP parameters
	l = len(megaNodes)
	m = len(megaNodes[0])

	""" In DARPgrid 0 stands for free space 
        1 stands for Obstacle
        2 stands for Drone
    """
	# DARPgrid = np.zeros((l, m))
	# for i in range(l):
	# 	for j in range(m):
	# 		DARPgrid[i][j] = int(megaNodes[i][j][2])
	DARPgrid=megaNodes[:,:,2].astype(int)


	rows = l
	cols = m

	# Check for grid connectivity (?)
	G2G = ConnectComponent()
	#connectivityTest = np.zeros((l, m))
	#for i in range(l):
		#for j in range(m):
			#connectivityTest[i][j] = abs(DARPgrid[i][j] - 1)
	connectivityTest=np.abs(DARPgrid-1)
	G2G.compactLabeling(connectivityTest, m, l, True)
	if G2G.getMaxLabel() > 1:
		print("\n\n !!! The environment grid MUST not have unreachable and/or closed shape regions !!! \n\n")
		exit()

	# Put drones in initial positions (close to physical or random)
	DARPgrid = initializeDARPGrid(randomInitPos, l, m, initial_positions, megaNodes, theta, shiftX,
								  shiftY)

	# // Parameters to run DARP
	MaxIter = 80000
	CCvariation = 0.01
	randomLevel = 0.0001
	dcells = 2
	importance = False

	#  DARP problem = new DARP(l, m, DARPgrid, MaxIter, CCvariation, randomLevel, dcells, importance, Rportions);
	poly = DARPinPoly(rows, cols, DARPgrid, MaxIter, CCvariation, randomLevel, dcells, importance, notEqualPortions,
					  portions)
