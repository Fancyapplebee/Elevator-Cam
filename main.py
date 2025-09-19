import math


def get_user_input(prompt):
    while True:
        try:
            value = float(input(prompt))
            if value > 0:
                return value
            else:
                print("  Error: Please enter a positive number.")
        except ValueError:
            print("  Error: Invalid input. Please enter a number.")


def calculate_elevator_performance(mb_grams, css_degrees, rpm, it, cgsubp, dpfp):
    """
    Calculates the ideal diameter and fastest time based on elevator system parameters.

    Args:
        mb_grams (float): Mass of the empty carrier bucket in grams.
        css_degrees (float): Cam slot slope in degrees.
        rpm (float): Motor rotation per minute.
        it (float): Input torque in Newton-meters.
        cgsubp (float): Center of gravity distance between bucket and pivot in meters.
        dpfp (float): Distance from pivot to follower pin in meters.
    """
    # --- Define constants and tolerances ---
    PIPE_LENGTH = 5.0  # meters
    TOLERANCE = 1.2
    GRAVITY = 9.81  # m/s^2

    # --- 1. Preliminary Conversions ---
    mb_kg = mb_grams / 1000.0
    css_radians = math.radians(css_degrees)

    # Prevent division by zero if sine of the angle is zero (0 or 180 degrees)
    if math.sin(css_radians) == 0:
        return {"error": "Cam slot slope cannot be 0 or 180 degrees as it would require infinite force."}

    # --- 2. Calculate Forces and Torques ---
    # FBD = Force Bucket Down at Cam
    fbd = (((mb_kg + 2 * PIPE_LENGTH) * GRAVITY * cgsubp) / (dpfp * math.sin(css_radians))) * TOLERANCE

    # --- 3. Calculate Ideal Radius and Diameter ---
    # RDM = Maximum Radius of Driving Gear
    # Derived from: IT/Tolerance = RDM * (((MB + 2L) * 9.81) + FBD)
    denominator = ((mb_kg + 2 * PIPE_LENGTH) * GRAVITY) + fbd

    if denominator == 0:
        return {"error": "Calculation error: Denominator for RDM is zero. Check input values."}

    rdm = (it / TOLERANCE) / denominator
    ideal_diameter = 2 * rdm

    # --- 4. Calculate System Speed and Time ---
    # Vertical Height Velocity (m/s)
    velocity = (rpm * (2 * math.pi * rdm)) / 60.0

    if velocity == 0:
        return {"error": "Calculated velocity is zero. The system will not move. Check RPM or input values."}

    fastest_time = PIPE_LENGTH / velocity

    return {
        "ideal_elevator_height": PIPE_LENGTH,
        "input_slope_angle": css_degrees,
        "ideal_diameter": ideal_diameter,
        "fastest_time": fastest_time
    }


if __name__ == "__main__":
    print("--- Elevator Performance Calculator ---")
    print("This program calculates the ideal dimensions and speed for your elevator system.")
    print("Please provide the following values:\n")

    # Get all inputs from the user
    mass_bucket = get_user_input("Enter Mass of Empty Carrier Bucket (in grams): ")
    cam_slope = get_user_input("Enter Cam Slot Slope (in degrees): ")
    motor_rpm = get_user_input("Enter Motor Rotation per Minute (RPM): ")
    input_torque = get_user_input("Enter Input Torque (in Newton-meters): ")
    cg_dist = get_user_input("Enter Center of Gravity Distance from Pivot (CGDBP in meters): ")
    pivot_dist = get_user_input("Enter Distance from Pivot to Follower Pin (DPFP in meters): ")

    print("\nCalculating...\n")

    # Perform calculation
    results = calculate_elevator_performance(mass_bucket, cam_slope, motor_rpm, input_torque, cg_dist, pivot_dist)

    # Display results
    if "error" in results:
        print(f"An error occurred: {results['error']}")
    else:
        print("--- Calculation Results ---")
        print(f"Ideal Elevator Height: {results['ideal_elevator_height']:.3f} meters")
        print(f"Given Slope of Angle:  {results['input_slope_angle']:.2f} degrees")
        print(f"Ideal Diameter:        {results['ideal_diameter']:.4f} meters")
        print(f"Fastest Time to Top:   {results['fastest_time']:.3f} seconds")
        print("---------------------------")
