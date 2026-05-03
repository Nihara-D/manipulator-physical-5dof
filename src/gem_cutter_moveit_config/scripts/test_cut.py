#!/usr/bin/env python3
"""
Simple test script to execute gem cuts via service call
"""

import rclpy
from rclpy.node import Node
import sys


def test_cut(cut_type='round_brilliant'):
    """Test executing a cut via service call"""
    rclpy.init()
    
    try:
        # Try to import the service
        try:
            from gem_cutter_moveit_config.srv import ExecuteCut
            service_type = ExecuteCut
        except ImportError:
            print("Warning: ExecuteCut service not found. Using std_srvs/Trigger instead.")
            print("Set cut_type via parameter: ros2 param set /gem_cutter_executor cut_type <type>")
            from std_srvs.srv import Trigger
            service_type = Trigger
        
        node = Node('test_cut_client')
        client = node.create_client(service_type, '/execute_cut')
        
        print(f"Waiting for service /execute_cut...")
        if not client.wait_for_service(timeout_sec=10.0):
            print("ERROR: Service /execute_cut not available")
            print("Make sure gem_cutter_executor node is running")
            return False
        
        print(f"Calling service with cut_type: {cut_type}")
        
        if service_type == ExecuteCut:
            request = ExecuteCut.Request()
            request.cut_type = cut_type
        else:
            request = Trigger.Request()
        
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future)
        
        if future.done():
            response = future.result()
            if hasattr(response, 'success'):
                success = response.success
                message = response.message if hasattr(response, 'message') else ""
            else:
                success = response.success
                message = response.message
            
            if success:
                print(f"SUCCESS: {message}")
            else:
                print(f"FAILED: {message}")
            return success
        else:
            print("ERROR: Service call timed out")
            return False
            
    except Exception as e:
        print(f"ERROR: {e}")
        import traceback
        traceback.print_exc()
        return False
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    cut_type = sys.argv[1] if len(sys.argv) > 1 else 'round_brilliant'
    
    if cut_type not in ['round_brilliant', 'pear', 'marquise']:
        print(f"ERROR: Invalid cut_type: {cut_type}")
        print("Valid options: round_brilliant, pear, marquise")
        sys.exit(1)
    
    success = test_cut(cut_type)
    sys.exit(0 if success else 1)



