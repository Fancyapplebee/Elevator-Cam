import numpy as np
import matplotlib.pyplot as plt
from typing import Dict, Tuple, Optional
import math

class ElevatorCamSystem:
    """
    Calculator for elevator cam system optimization.
    All mass units in grams, length units in meters.
    """
    
    def __init__(self):
        # Constants
        self.g = 9.81  # Gravity (m/s^2)
        self.friction_tolerance = 1.2
        self.cam_tolerance = 1.2
        
        # Set Values (to be initialized)
        self.MB = None  # Mass of empty carrier bucket (grams)
        self.CSS = None  # Cam slot slope (radians)
        self.RPM = None  # Rotation per minute
        self.IT = None  # Input torque (N⋅m)
        self.CGDBP = None  # Center of gravity distance between bucket and pivot (m)
        self.DPFP = None  # Distance from pivot to follower pin (m)
        
        # Calculated values
        self.RDM = None  # Maximum radius of driving gear (m)
        
    def set_parameters(self, MB: float, CSS_degrees: float, RPM: float, IT: float,
                      CGDBP: float, DPFP: float):
        """
        Set the system parameters.
        
        Args:
            MB: Mass of empty carrier bucket (grams)
            CSS_degrees: Cam slot slope (degrees - will be converted to radians)
            RPM: Motor rotation per minute
            IT: Input torque (N⋅m)
            CGDBP: Center of gravity distance between bucket and pivot (m)
            DPFP: Distance from pivot to follower pin (m)
        """
        self.MB = MB
        self.CSS = math.radians(CSS_degrees)  # Convert to radians
        self.RPM = RPM
        self.IT = IT
        self.CGDBP = CGDBP
        self.DPFP = DPFP
        
    def calculate_FBD(self, load_mass: float) -> float:
        """
        Calculate Force Bucket Down at cam.
        
        Args:
            load_mass: Mass of load (grams)
            
        Returns:
            Force bucket down (N)
        """
        if self.CSS == 0 or self.DPFP == 0:
            return float('inf')
        
        total_mass_kg = (self.MB + load_mass) / 1000  # Convert to kg
        FBD = (total_mass_kg * self.g * self.CGDBP) / (self.DPFP * math.sin(self.CSS))
        FBD *= self.cam_tolerance  # Apply tolerance
        return FBD
    
    def calculate_TBT(self, load_mass: float, RD: float) -> float:
        """
        Calculate Torque Bucket Tip.
        
        Args:
            load_mass: Mass of load (grams)
            RD: Radius of driving gear (m)
            
        Returns:
            Torque bucket tip (N⋅m)
        """
        FBD = self.calculate_FBD(load_mass)
        return FBD * RD
    
    def calculate_TL(self, load_mass: float, RDM: float) -> float:
        """
        Calculate Torque of Elevator Lift.
        
        Args:
            load_mass: Mass of load (grams)
            RDM: Maximum radius of driving gear (m)
            
        Returns:
            Torque of elevator lift (N⋅m)
        """
        total_mass_kg = (self.MB + load_mass) / 1000  # Convert to kg
        TL = total_mass_kg * self.g * RDM
        TL *= self.friction_tolerance  # Apply tolerance
        return TL
    
    def calculate_RDM(self, load_mass: float) -> float:
        """
        Calculate Maximum Radius of Driving Gear.
        
        Args:
            load_mass: Mass of load (grams)
            
        Returns:
            Maximum radius of driving gear (m)
        """
        total_mass_kg = (self.MB + load_mass) / 1000  # Convert to kg
        
        # First calculate TBT with initial estimate
        # We need to iterate since RDM appears in TBT calculation
        RDM_estimate = 0.1  # Initial estimate (m)
        
        for _ in range(10):  # Iterate to converge
            TBT = self.calculate_TBT(load_mass, RDM_estimate)
            RDM_new = (self.IT / self.friction_tolerance - TBT) / (total_mass_kg * self.g)
            
            if abs(RDM_new - RDM_estimate) < 0.0001:  # Convergence check
                break
            RDM_estimate = RDM_new
            
        return RDM_estimate
    
    def calculate_velocity(self, RDM: float) -> float:
        """
        Calculate Vertical Height Velocity.
        
        Args:
            RDM: Maximum radius of driving gear (m)
            
        Returns:
            Vertical velocity (m/s)
        """
        return self.RPM * (2 * math.pi * RDM) / 60
    
    def calculate_torque_required(self, load_mass: float, RDM: float) -> float:
        """
        Calculate Total Torque Required.
        
        Args:
            load_mass: Mass of load (grams)
            RDM: Maximum radius of driving gear (m)
            
        Returns:
            Total torque required (N⋅m)
        """
        TL = self.calculate_TL(load_mass, RDM)
        TBT = self.calculate_TBT(load_mass, RDM)
        return (TL + TBT) * self.friction_tolerance
    
    def analyze_height_range(self, min_height: float = 0.001, max_height: float = 10.0, 
                           num_points: int = 100) -> Dict:
        """
        Analyze system performance across a range of heights (loads).
        
        Args:
            min_height: Minimum height/load (interpreted as kg for this analysis)
            max_height: Maximum height/load (kg)
            num_points: Number of points to analyze
            
        Returns:
            Dictionary containing analysis results
        """
        heights = np.linspace(min_height, max_height, num_points)
        loads = heights * 1000  # Convert to grams (assuming height represents load in kg)
        
        results = {
            'loads': loads,
            'heights': heights,
            'RDM': [],
            'velocity': [],
            'FBD': [],
            'TBT': [],
            'TL': [],
            'torque_required': [],
            'feasible': []
        }
        
        for load in loads:
            RDM = self.calculate_RDM(load)
            velocity = self.calculate_velocity(RDM)
            FBD = self.calculate_FBD(load)
            TBT = self.calculate_TBT(load, RDM)
            TL = self.calculate_TL(load, RDM)
            torque_req = self.calculate_torque_required(load, RDM)
            
            results['RDM'].append(RDM)
            results['velocity'].append(velocity)
            results['FBD'].append(FBD)
            results['TBT'].append(TBT)
            results['TL'].append(TL)
            results['torque_required'].append(torque_req)
            results['feasible'].append(torque_req <= self.IT)
            
        return results
    
    def find_optimal_load(self) -> Tuple[float, Dict]:
        """
        Find the optimal load that maximizes utilization while staying within torque limits.
        
        Returns:
            Tuple of (optimal_load_grams, performance_metrics)
        """
        # Binary search for maximum feasible load
        min_load = 1  # grams
        max_load = 100000  # grams (100 kg)
        
        while max_load - min_load > 0.1:
            mid_load = (min_load + max_load) / 2
            RDM = self.calculate_RDM(mid_load)
            torque_req = self.calculate_torque_required(mid_load, RDM)
            
            if torque_req <= self.IT:
                min_load = mid_load
            else:
                max_load = mid_load
        
        optimal_load = min_load
        RDM_opt = self.calculate_RDM(optimal_load)
        
        metrics = {
            'optimal_load_g': optimal_load,
            'optimal_load_kg': optimal_load / 1000,
            'RDM': RDM_opt,
            'velocity': self.calculate_velocity(RDM_opt),
            'FBD': self.calculate_FBD(optimal_load),
            'TBT': self.calculate_TBT(optimal_load, RDM_opt),
            'TL': self.calculate_TL(optimal_load, RDM_opt),
            'torque_required': self.calculate_torque_required(optimal_load, RDM_opt),
            'torque_utilization': self.calculate_torque_required(optimal_load, RDM_opt) / self.IT * 100
        }
        
        return optimal_load, metrics
    
    def plot_analysis(self, results: Dict):
        """
        Create visualization plots for the analysis results.
        """
        fig, axes = plt.subplots(2, 3, figsize=(15, 10))
        fig.suptitle('Elevator Cam System Analysis', fontsize=16)
        
        # Plot 1: RDM vs Load
        axes[0, 0].plot(results['loads'], results['RDM'])
        axes[0, 0].set_xlabel('Load (grams)')
        axes[0, 0].set_ylabel('Max Radius of Driving Gear (m)')
        axes[0, 0].set_title('RDM vs Load')
        axes[0, 0].grid(True)
        
        # Plot 2: Velocity vs Load
        axes[0, 1].plot(results['loads'], results['velocity'])
        axes[0, 1].set_xlabel('Load (grams)')
        axes[0, 1].set_ylabel('Velocity (m/s)')
        axes[0, 1].set_title('Vertical Velocity vs Load')
        axes[0, 1].grid(True)
        
        # Plot 3: Forces vs Load
        axes[0, 2].plot(results['loads'], results['FBD'], label='Force Bucket Down')
        axes[0, 2].set_xlabel('Load (grams)')
        axes[0, 2].set_ylabel('Force (N)')
        axes[0, 2].set_title('Forces vs Load')
        axes[0, 2].legend()
        axes[0, 2].grid(True)
        
        # Plot 4: Torques vs Load
        axes[1, 0].plot(results['loads'], results['TBT'], label='Torque Bucket Tip')
        axes[1, 0].plot(results['loads'], results['TL'], label='Torque Lift')
        axes[1, 0].plot(results['loads'], results['torque_required'], label='Total Required')
        axes[1, 0].axhline(y=self.IT, color='r', linestyle='--', label='Input Torque Limit')
        axes[1, 0].set_xlabel('Load (grams)')
        axes[1, 0].set_ylabel('Torque (N⋅m)')
        axes[1, 0].set_title('Torques vs Load')
        axes[1, 0].legend()
        axes[1, 0].grid(True)
        
        # Plot 5: Feasibility
        feasible_loads = [l for l, f in zip(results['loads'], results['feasible']) if f]
        infeasible_loads = [l for l, f in zip(results['loads'], results['feasible']) if not f]
        
        if feasible_loads:
            axes[1, 1].scatter(feasible_loads, 
                             [results['torque_required'][i] for i, l in enumerate(results['loads']) if l in feasible_loads],
                             c='green', label='Feasible', alpha=0.6)
        if infeasible_loads:
            axes[1, 1].scatter(infeasible_loads,
                             [results['torque_required'][i] for i, l in enumerate(results['loads']) if l in infeasible_loads],
                             c='red', label='Infeasible', alpha=0.6)
        axes[1, 1].axhline(y=self.IT, color='r', linestyle='--', label='Input Torque Limit')
        axes[1, 1].set_xlabel('Load (grams)')
        axes[1, 1].set_ylabel('Required Torque (N⋅m)')
        axes[1, 1].set_title('Feasibility Analysis')
        axes[1, 1].legend()
        axes[1, 1].grid(True)
        
        # Plot 6: Efficiency
        efficiency = [(self.IT - tr) / self.IT * 100 if tr <= self.IT else 0 
                     for tr in results['torque_required']]
        axes[1, 2].plot(results['loads'], efficiency)
        axes[1, 2].set_xlabel('Load (grams)')
        axes[1, 2].set_ylabel('Torque Margin (%)')
        axes[1, 2].set_title('Torque Margin vs Load')
        axes[1, 2].grid(True)
        
        plt.tight_layout()
        plt.show()


# Example usage
def main():
    # Create system instance
    system = ElevatorCamSystem()
    
    # Example parameters - you'll need to set these to your actual values
    system.set_parameters(
        MB=500,          # Mass of empty bucket (grams)
        CSS_degrees=30,  # Cam slot slope (degrees)
        RPM=60,          # Rotation per minute
        IT=10,           # Input torque (N⋅m)
        CGDBP=0.2,       # CG distance bucket-pivot (m)
        DPFP=0.15        # Distance pivot-follower pin (m)
    )
    
    print("=" * 60)
    print("ELEVATOR CAM SYSTEM OPTIMIZER")
    print("=" * 60)
    
    # Find optimal load
    optimal_load, metrics = system.find_optimal_load()
    
    print("\nOPTIMAL CONFIGURATION:")
    print("-" * 40)
    print(f"Optimal Load: {metrics['optimal_load_g']:.2f} grams ({metrics['optimal_load_kg']:.3f} kg)")
    print(f"Max Radius of Driving Gear: {metrics['RDM']:.4f} m")
    print(f"Vertical Velocity: {metrics['velocity']:.4f} m/s")
    print(f"Force Bucket Down: {metrics['FBD']:.2f} N")
    print(f"Torque Bucket Tip: {metrics['TBT']:.3f} N⋅m")
    print(f"Torque Elevator Lift: {metrics['TL']:.3f} N⋅m")
    print(f"Total Torque Required: {metrics['torque_required']:.3f} N⋅m")
    print(f"Torque Utilization: {metrics['torque_utilization']:.1f}%")
    
    # Analyze range of heights/loads
    print("\n" + "=" * 60)
    print("ANALYZING SYSTEM ACROSS LOAD RANGE...")
    results = system.analyze_height_range(min_height=0.001, max_height=10.0)
    
    # Find maximum feasible load
    max_feasible_idx = -1
    for i, feasible in enumerate(results['feasible']):
        if feasible:
            max_feasible_idx = i
    
    if max_feasible_idx >= 0:
        print(f"\nMaximum Feasible Load: {results['loads'][max_feasible_idx]:.2f} grams")
        print(f"At Maximum Load:")
        print(f"  - RDM: {results['RDM'][max_feasible_idx]:.4f} m")
        print(f"  - Velocity: {results['velocity'][max_feasible_idx]:.4f} m/s")
        print(f"  - Required Torque: {results['torque_required'][max_feasible_idx]:.3f} N⋅m")
    
    # Plot results
    print("\nGenerating analysis plots...")
    system.plot_analysis(results)
    
    # Interactive mode for custom calculations
    print("\n" + "=" * 60)
    print("INTERACTIVE MODE")
    print("Enter 'q' to quit")
    print("-" * 40)
    
    while True:
        try:
            user_input = input("\nEnter load mass in grams (or 'q' to quit): ")
            if user_input.lower() == 'q':
                break
            
            load = float(user_input)
            RDM = system.calculate_RDM(load)
            velocity = system.calculate_velocity(RDM)
            torque_req = system.calculate_torque_required(load, RDM)
            
            print(f"\nResults for {load:.2f} grams:")
            print(f"  - Max Radius of Driving Gear: {RDM:.4f} m")
            print(f"  - Vertical Velocity: {velocity:.4f} m/s")
            print(f"  - Required Torque: {torque_req:.3f} N⋅m")
            
            if torque_req <= system.IT:
                print(f"  - Status: FEASIBLE (Margin: {(system.IT - torque_req)/system.IT*100:.1f}%)")
            else:
                print(f"  - Status: INFEASIBLE (Exceeds by: {(torque_req - system.IT)/system.IT*100:.1f}%)")
                
        except ValueError:
            print("Invalid input. Please enter a number or 'q' to quit.")
        except Exception as e:
            print(f"Error: {e}")

if __name__ == "__main__":
    main()
