import numpy as np
from tabulate import tabulate
from colorama import Fore, Style

def validation_hdbk(A,B):
    """
    This function validates the linear RCAM model against RCAM handbook[1] results presented in 285,286
        Inputs:
        =========================
            - A: (n x n) State jacobian matrix (original state ordering)
            - B: (n x m) Control jacobian matrix (original state ordering)
    
        Returns:
        =========================
            - A_transformed: (n x n) Reordered state matrix decoupling longitudinal and lateral-directional dynamics 
            - B_transformed: (n x m) Reordered control input matrix matching A_transformed
    """


    # ----- Step 1. Similarity transformation to reorder and decouple states -----
    # Reorders states from [u, v, w, p, q, r, phi, theta, psi]
    # to [q, theta, u, w, p, r, phi, psi, v]
    STM = np.array([[0,0,1,0,0,0,0,0,0], 
                    [0,0,0,0,0,0,0,0,1], 
                    [0,0,0,1,0,0,0,0,0],
                    [0,0,0,0,1,0,0,0,0], 
                    [1,0,0,0,0,0,0,0,0], 
                    [0,0,0,0,0,1,0,0,0],
                    [0,0,0,0,0,0,1,0,0], 
                    [0,1,0,0,0,0,0,0,0], 
                    [0,0,0,0,0,0,0,1,0]])

    A_transformed = np.transpose(STM)@A@STM
    B_transformed = np.transpose(STM)@B

        # ----- Step 2. Report linearization results -----
    print("\n")
    print("="*50)
    print(Style.BRIGHT + "*** VALIDATION AGAINST RCAM HANDBOOK RESULTS ***" )
    print("="*50)
    print("")


    # ----- Display decoupled LONGITUDINAL state matrix ------
    print(Style.BRIGHT + "- LONGITUDINAL STATE MATRIX [A]:")

    state_derivatives = ["q_dot", "theta_dot", "u_dot", "w_dot"]

    A_table = []
    for i in range(4):

        row = []
        row.append(Style.BRIGHT + state_derivatives[i] + Style.NORMAL)
    
        for j in range(4):

            if np.abs(A_transformed[i,j]) <= 1e-4:
                row.append("0.0")
            else:
                row.append(f"{A_transformed[i,j]:.4f}")

        A_table.append(row)

    header = [" ","q", "theta", "u", "w"]
    
    print(tabulate(A_table,
                   headers=header, 
                   tablefmt="fancy_grid", 
                   stralign="center",
                   disable_numparse=True))



# ----- Display decoupled LONGITUDINAL control input matrix B ------
    print("\n")
    print(Style.BRIGHT + "- DECOUPLED LONGITUDINAL INPUT MATRIX [B]:" + Style.NORMAL)

    B_table = []
    for i in range(4):

        row = []
        row.append(Style.BRIGHT + state_derivatives[i] + Style.NORMAL)
        
        for j in range(5):

            if j == 1 or j == 3 or j == 4:
                if np.abs(B_transformed[i,j]) <= 1e-4:
                    row.append("0.0")
                else:
                    row.append(f"{B_transformed[i,j]:.4f}")
            
        B_table.append(row)

    header = [Style.BRIGHT +" ","delta_e", "delta_th1", "delta_th2" + Style.NORMAL]
    
    print(tabulate(B_table,
                   headers=header, 
                   tablefmt="fancy_grid", 
                   stralign="center",
                   disable_numparse=True))





    # ----- Display decoupled LATERAL/DIRECTIONAL state matrix ------
    print(Style.BRIGHT + "- LATERAL/DIRECTIONAL STATE MATRIX [A]:")

    state_derivatives = ["p_dot", "r_dot", "phi_dot", "psi_dot", "v_dot"]

    A_table = []
    for i in range(5):

        row = []
        row.append(Style.BRIGHT + state_derivatives[i] + Style.NORMAL)
    
        for j in range(5):

            if np.abs(A_transformed[i+4,j+4]) <= 1e-4:
                row.append("0.0")
            else:
                row.append(f"{A_transformed[i+4,j+4]:.4f}")
        
        A_table.append(row)

    header = [" ", "p", "r", "phi", "psi", "v"]
    
    print(tabulate(A_table,
                   headers=header, 
                   tablefmt="fancy_grid", 
                   stralign="center",
                   disable_numparse=True))


# ----- Display decoupled LATERAL/DIRECTIONAL control input matrix B ------
    print("\n")
    print(Style.BRIGHT + "- DECOUPLED LATERAL/DIRECTIONAL INPUT MATRIX [B]:" + Style.NORMAL)

    B_table = []
    for i in range(5):

        row = []
        row.append(Style.BRIGHT + state_derivatives[i] + Style.NORMAL)
        
        for j in range(5):

            if j == 0 or j == 2:
                if np.abs(B_transformed[i+4,j]) <= 1e-4:
                    row.append("0.0")
                else:
                    row.append(f"{B_transformed[i+4,j]:.4f}")
            
        B_table.append(row)

    header = [Style.BRIGHT +" ","delta_a", "delta_r" + Style.NORMAL]
    
    print(tabulate(B_table,
                   headers=header, 
                   tablefmt="fancy_grid", 
                   stralign="center",
                   disable_numparse=True))




    return A_transformed, B_transformed
