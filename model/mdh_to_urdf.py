import math

def get_matrix(alpha, a, theta, d):
    """
    Returns the 4x4 transformation matrix for Modified DH.
    Order: RotX(alpha) * TransX(a) * RotZ(theta) * TransZ(d)
    """
    ca = math.cos(alpha)
    sa = math.sin(alpha)
    ct = math.cos(theta)
    st = math.sin(theta)

    # Combined Matrix M = Rx(alpha) * Tx(a) * Rz(theta) * Tz(d)
    # Row 1
    r11 = ct
    r12 = -st
    r13 = 0
    px  = a 

    # Row 2
    r21 = ca * st
    r22 = ca * ct
    r23 = -sa
    py  = -d * sa

    # Row 3
    r31 = sa * st
    r32 = sa * ct
    r33 = ca
    pz  = d * ca

    return [[r11, r12, r13, px],
            [r21, r22, r23, py],
            [r31, r32, r33, pz],
            [0, 0, 0, 1]]

def rotation_matrix_to_rpy(R):
    """
    Converts a 3x3 rotation matrix to Euler Angles (Roll, Pitch, Yaw)
    corresponding to URDF's 'xyz' fixed axis convention (Extrinsic XYZ or Intrinsic ZYX).
    """
    # R = Rz(y) * Ry(p) * Rx(r)
    # sy = R21/cp, cy = R11/cp
    # sp = -R31
    # sr = R32/cp, cr = R33/cp
    
    pitch = math.asin(-max(min(R[2][0], 1.0), -1.0))
    
    if abs(R[2][0]) < 0.99999:
        roll = math.atan2(R[2][1], R[2][2])
        yaw = math.atan2(R[1][0], R[0][0])
    else:
        # Gimbal lock
        roll = 0
        yaw = math.atan2(-R[0][1], R[1][1])
        
    return roll, pitch, yaw

def main():
    # User provided parameters
    # arrays: a, alpha, d, theta
    MDH_PARAMS = [
        # a, alpha, d, theta
        (0.0,    0.0,        0.257,  math.pi),     # Joint 1
        (0.0,    math.pi/2,  0.0,    1.3986),      # Joint 2
        (0.3052, 0.0,        0.0,    1.743),       # Joint 3
        (-0.068, math.pi/2,  0.3433, math.pi),     # Joint 4
        (0.0,    math.pi/2,  0.0,    math.pi),     # Joint 5
        (0.0,    math.pi/2,  0.0,    0.0)          # Joint 6
    ]
    
    xml = ['<?xml version="1.0"?>', '<robot name="mdh_robot">']
    
    # Common Materials
    xml.append('<material name="blue"><color rgba="0 0 0.8 1"/></material>')
    xml.append('<material name="white"><color rgba="1 1 1 1"/></material>')
    
    # Base Link
    xml.append('<link name="base_link"/>')
    
    parent = "base_link"
    
    # We need to calculate visuals. 
    # The visual for Link N connects Joint N to Joint N+1.
    # The position of Joint N+1 is determined by Param[N+1] (Wait, MDH indexing).
    # Let's stick to standard URDF: link N is child of joint N.
    # The geometry of link N should visualize the "bone" leading to joint N+1.
    # Joint N+1's position relative to Joint N is defined by MDH row N+1.
    
    for i, (a, alpha, d, theta) in enumerate(MDH_PARAMS):
        child = f"link{i+1}"
        joint = f"joint{i+1}"
        
        # 1. Calculate Joint Origin (Transform from Parent Frame to Child Frame)
        T = get_matrix(alpha, a, theta, d)
        r, p, y = rotation_matrix_to_rpy(T)
        
        xyz_str = f"{T[0][3]:.4f} {T[1][3]:.4f} {T[2][3]:.4f}"
        rpy_str = f"{r:.4f} {p:.4f} {y:.4f}"
        
        # 2. Create Joint
        xml.append(f'<joint name="{joint}" type="revolute">')
        xml.append(f'  <parent link="{parent}"/>')
        xml.append(f'  <child link="{child}"/>')
        xml.append(f'  <origin xyz="{xyz_str}" rpy="{rpy_str}"/>')
        xml.append(f'  <axis xyz="0 0 1"/>')
        xml.append(f'  <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>')
        xml.append(f'</joint>')
        
        # 3. Create Link
        # To make visuals correct, we check the NEXT transformation to see where the next joint is.
        # If it's the last link, we just make a small cap.
        visual_geo = ""
        if i < len(MDH_PARAMS) - 1:
            next_a, next_alpha, next_d, _ = MDH_PARAMS[i+1]
            
            # Calculate position of next joint in THIS link's frame
            # MDH: P_next = [a, -d*sin(alpha), d*cos(alpha)] using NEXT params
            # Note: a is along X. d is along Z_next (which is rotated).
            # The translation part of MDH T matrix (Px, Py, Pz) is exactly the position of the next frame origin.
            
            T_next = get_matrix(next_alpha, next_a, 0, next_d) # theta doesn't affect origin position
            nx, ny, nz = T_next[0][3], T_next[1][3], T_next[2][3]
            
            length = math.sqrt(nx*nx + ny*ny + nz*nz)
            
            if length > 0.001:
                # Orientation calculation for Cylinder
                # We need a transform that maps (0,0,1) [cylinder Z] to the vector (nx, ny, nz)
                # Simple approach: midpoint and RPY
                
                # Midpoint
                mx, my, mz = nx/2, ny/2, nz/2
                
                # Cylinder alignment
                # Default cylinder is along Z. We want it along Vector V.
                # Axis angle between Z (0,0,1) and V normalized.
                v_norm = length
                vx, vy, vz = nx/v_norm, ny/v_norm, nz/v_norm
                
                # Rotation axis = Z cross V
                ax = -vy
                ay = vx
                az = 0
                
                # Angle = acos(vz)
                angle = math.acos(vz)
                
                # Convert Axis-Angle to RPY (this is complex inside loop, simplified approach:
                # If mainly X-axis (MDH 'a'), rotate 90 around Y.
                # If mainly Z-axis (MDH 'd'), rotate 0.
                
                # Robust RPY for cylinder:
                # Pitch = atan2(sqrt(vx*vx + vy*vy), vz) ? No.
                # Let's just use the calculated Roll/Pitch for visual.
                cy_r = 0
                cy_p = math.atan2(math.sqrt(vx*vx+vy*vy), vz)
                cy_y = math.atan2(vy, vx)
                
                # The cylinder is created along Z, then rotated by cy_p about Y? 
                # Actually, let's just use a box for simplicity or pre-rotated cylinder
                # Cylinder along Z.
                # Rotate vector (0,0,1) to (vx,vy,vz).
                # Rotate about Y by pitch, Z by yaw.
                
                # Correct logic:
                # Yaw (Z) rotates (1,0,0) to (vx, vy, 0).
                # Pitch (Y) rotates (0,0,1) to (vx, vy, vz).
                pitch_vis = math.atan2(math.sqrt(nx*nx + ny*ny), nz)
                yaw_vis = math.atan2(ny, nx)
                
                visual_geo = f"""
                <visual>
                    <geometry><cylinder length="{length}" radius="0.04"/></geometry>
                    <origin xyz="{mx} {my} {mz}" rpy="0 {pitch_vis} {yaw_vis}"/>
                    <material name="{"white" if i%2==0 else "blue"}"/>
                </visual>
                """
        
        xml.append(f'<link name="{child}">')
        if visual_geo:
            xml.append(visual_geo)
        else:
            # Placeholder for zero length or end link
            xml.append(f'<visual><geometry><sphere radius="0.05"/></geometry><material name="blue"/></visual>')
        xml.append(f'</link>')
        
        parent = child

    xml.append('</robot>')
    
    with open("robot_mdh.urdf", "w") as f:
        f.write("\n".join(xml))

if __name__ == "__main__":
    main()