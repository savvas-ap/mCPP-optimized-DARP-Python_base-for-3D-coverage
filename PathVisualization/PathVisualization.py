import matplotlib.pyplot as plt

""" Paths Visualization"""


class Plot:

	def __init__(self, cart, cartObst, droneNo, missionWaypointsNED):
		self.cart = cart
		self.cartObst = cartObst
		self.droneNo = droneNo
		self.missionWaypointsNED = missionWaypointsNED

	def plot(self):


		polyx = []
		polyy = []
		for i in range(len(self.cart)):

			polyx.append(self.cart[i][0])
			polyy.append(self.cart[i][1])
		polyx.append(self.cart[0][0])
		polyy.append(self.cart[0][1])

		# plot polygon
		plt.plot(polyx, polyy)

		if len(self.cartObst) > 0:
			obstx = []
			obsty = []
			for i in range(len(self.cartObst)):
				for j in range(len(self.cartObst[i])):
					obstx.append(self.cartObst[i][j][0])
					obsty.append(self.cartObst[i][j][1])
			obstx.append(self.cartObst[0][0][0])
			obsty.append(self.cartObst[0][0][1])

			# plot Obstacle polygon
			plt.plot(obstx, obsty)

		x = [[] for _ in range(self.droneNo)]
		y = [[] for _ in range(self.droneNo)]

		for i in range(self.droneNo):
			for j in range(len(self.missionWaypointsNED[i])):
				for k in range(len(self.missionWaypointsNED[i][j])):
					for l in range(len(self.missionWaypointsNED[i][j][k])):
						x[i].append(self.missionWaypointsNED[i][j][k][0])
						y[i].append(self.missionWaypointsNED[i][j][k][1])

		# plot path for each robot
		for i in range(self.droneNo):
			plt.plot(x[i], y[i])

		# Merge all in one figure
		plt.show()
