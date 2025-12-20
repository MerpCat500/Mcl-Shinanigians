import asyncio
import json
import matplotlib
import subprocess
import time

import numpy as np

matplotlib.use("Qt5Agg")  # or "Qt5Agg"

from matplotlib import pyplot as plt

from websockets.legacy.server import serve


class MCLVisualizer:
    def __init__(self):
        self.figure = plt.figure(1)
        self.map = self.figure.add_subplot(1, 2, 1)
        self.error_graph = self.figure.add_subplot(1, 2, 2)
        self.last_errors = []
        self.last_iterations = []
        self.last_weights = []

        self.runtime = True
        self.server_task = None
        self.last_time = 0.0

        self.data = None

    def start(self):
        self.last_time = time.time()
        plt.ion()  # Enable interactive mode for plotting


    async def handler(self, websocket):

        while self.runtime:
            self.delta_time = time.time() - self.last_time

            await websocket.send(f"Update {self.delta_time}")

            message = await websocket.recv()

            # Fix trailing comma issue in JSON (e.g., ],} -> ]})
            if isinstance(message, str):
                message = message.replace(",}", "}").replace(",]", "]")

            try:
                self.data = json.loads(message)  # Process the received JSON message
                self.draw_data()
            
            except :
                print (message)

        await websocket.send("Close")
        

    def draw_data(self):
        self.map.cla()  # Clear the current map plot
        self.map.set_title("MCL Visualization")
        self.map.set_xlabel("X (inches)")
        self.map.set_ylabel("Y (inches)")
        self.map.axis((0, 144, 0, 144))
        self.map.set_xticks((0, 24, 48, 72, 96, 120 , 144))
        self.map.set_yticks((0, 24, 48, 72, 96, 120 , 144))
        self.map.grid(True)
        self.map.set_aspect('equal')



        particle_x_values = []
        particle_y_values = []

        for Point in self.data["Update"]["Particles"]:
            particle_x_values.append(Point[0])
            particle_y_values.append(Point[1])

        self.map.scatter(particle_x_values, particle_y_values, s=2, marker='o')  # Plot particles 

        particle_x_values.clear()
        particle_y_values.clear()


        robot_x, robot_y, robot_theta = self.data["Update"]["Robot"]

        self.map.quiver(robot_x, robot_y,  np.cos(np.pi / 2.0 - robot_theta),  np.sin(np.pi / 2.0 - robot_theta),
                    color='r', scale=20, width=0.005)  # Plot robot direction


        self.error_graph.cla()  # Clear the error graph plot
        self.error_graph.set_title("Error Over Time")
        self.error_graph.set_xlabel("Iterations (n)")
        self.error_graph.set_ylabel("Error (inches)")

        self.last_iterations.append(self.data["Iteration"])

        pose_estimation  = [0,0]
        for Point in self.data["Update"]["Particles"]:
            pose_estimation[0] += Point[0] * Point[2]
            pose_estimation[1] += Point[1] * Point[2]

        self.last_errors.append(np.sqrt((pose_estimation[0] - robot_x) ** 2 + (pose_estimation[1] - robot_y) ** 2))
        self.error_graph.plot(self.last_iterations, self.last_errors, 'b-')  # Plot error over time

        self.last_weights.append(self.data['Update']['Variance'])
        self.error_graph.plot(self.last_iterations, self.last_weights, 'r-')  # Plot weights over time



        plt.draw()  # Redraw the plot
        self.last_time = time.time()
        plt.pause(0.01)  # Pause to allow the plot to update

        self.figure.canvas.mpl_connect('close_event', self.on_close)



    def on_close(self, event):  
        # for error in self.last_errors:
            
        self.runtime = False
        # Schedule shutdown on the event loop
        if self.server_task:
            self.server_task.cancel()



async def main():
    visualizer = MCLVisualizer()

    try:
        async with serve(visualizer.handler, "", 8001) as server:
            subprocess.Popen(["make", "clean"], cwd="../")
            time.sleep(0.5)  # Give the server a moment to start
            subprocess.Popen(["make", "all"], cwd="../")
            time.sleep(2.0)  # Give the server a moment to start
            subprocess.Popen(["make", "run"], cwd="../")

            visualizer.start()
            visualizer.server_task = asyncio.current_task()
            await server.serve_forever()
            
    except asyncio.CancelledError:
        print("Server shutting down...")
    finally:
        print("Program terminated.")


if __name__ == "__main__":
    asyncio.run(main())
