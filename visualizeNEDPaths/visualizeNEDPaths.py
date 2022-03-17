import matplotlib.pyplot as plt

""" Path NED Visualization with initial positions"""


class PlotNEDPaths:

	def __init__(self, cart, cartObst, droneNo, missionWaypointsNED, init_posNED):
		self.cart = cart
		self.cartObst = cartObst
		self.droneNo = droneNo
		self.missionWaypointsNED = missionWaypointsNED
		self.init_posNED = init_posNED


	def plot(self):

		plt.figure()

		polyx = []
		polyy = []
		for i in range(len(self.cart)):

			polyx.append(self.cart[i][0])
			polyy.append(self.cart[i][1])
		polyx.append(self.cart[0][0])
		polyy.append(self.cart[0][1])


		if len(self.cartObst) > 0:
			obstx = []
			obsty = []
			for i in range(len(self.cartObst)):
				for j in range(len(self.cartObst[i])):
					obstx.append(self.cartObst[i][j][0])
					obsty.append(self.cartObst[i][j][1])
			obstx.append(self.cartObst[0][0][0])
			obsty.append(self.cartObst[0][0][1])



		x = [[] for _ in range(self.droneNo)]
		y = [[] for _ in range(self.droneNo)]

		x_init_pos = [[] for _ in range(self.droneNo)]
		y_init_pos = [[] for _ in range(self.droneNo)]

		for i in range(self.droneNo):
			x_init_pos[i].append(self.init_posNED[i][0])
			y_init_pos[i].append(self.init_posNED[i][1])
			for j in range(len(self.missionWaypointsNED[i][0])):
				#for k in range(len(self.missionWaypointsNED[i][j])):
					#for l in range(len(self.missionWaypointsNED[i][j][k])):
						x[i].append(self.missionWaypointsNED[i][0][j][0])
						y[i].append(self.missionWaypointsNED[i][0][j][1])

		# plot path for each robot + init_pos
		for i in range(self.droneNo):
			plt.plot(x[i], y[i])
			plt.scatter(x_init_pos[i], y_init_pos[i], cmap='RdYlBu')

		# plot polygon
		plt.plot(polyx, polyy, '--', color='black')
		# plot Obstacle polygon
		plt.plot(obstx, obsty, '--', color='red')

		# Merge all in one figure
		plt.show()

