This folder contains the source folder with files for running the ball thrower robot. The main contents are:
- xarmrob & xarmrob_interfaces
	These are general solution nodes for commanding positions to the robot. The solutions were provided by Professor Adamczyk, but were previously derived myself. Use of his code is to maintain other examples to look at and use code that is clear

- aruco_ball_picker
	This folder contains programs that view, pick, and throw a ball. The three main launch files are vision, ColorBallPicker, and BallThrower. vision displays the coordinate frames of the aruco marker, the robots coordinate frame, and the ball location in the robots frame. The ColorBallPicker sends commands of the balls location to pick the ball and return to a home position, then drop the ball. BallThrower builds on the picker, adding a sequence of throwing the ball before returning to home. BallThrower also loops, so that multiple balls can be picked in sequence. 

To Run: 
	Add the src folder to a ros workspace, run colcon build for the package, then ros2 launch one of the launch files. Parameters can be edited in the params.yaml file, or some parameters are in the respective python node scripts. The parameters edited are in params, but some parameters (such as link lengths) would need to be edited in xarmrob if this is run on a different robot. 