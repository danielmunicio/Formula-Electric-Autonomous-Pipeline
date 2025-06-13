import numpy as np
import matplotlib.pyplot as plt
import matplotlib
from scipy.spatial import Voronoi, voronoi_plot_2d
from scipy.spatial.distance import cdist
from scipy.interpolate import interp1d
import networkx as nx
if __name__ != '__main__': # allow running this as a file outside ROS
    from all_settings.all_settings import ConeOrderingSettings as settings
    if settings.MAKE_DEBUG_PLOTS:
        plt.ion()
        matplotlib.use('Qt5Agg')
        fig, ax = plt.subplots()
else:
    plt.ion()
    matplotlib.use('Qt5Agg')
    fig, ax = plt.subplots()
def generate_points(num_blue, num_yellow, x_range=(0, 10), y_range=(0, 10)):
    """Generate random blue and yellow points within given ranges."""
    blue_points = np.random.uniform(low=x_range[0], high=x_range[1], size=(num_blue, 2))
    yellow_points = np.random.uniform(low=y_range[0], high=y_range[1], size=(num_yellow, 2))
    left = [(6.11, 2.8), (6.109119415283203, 2.77589750289917), (8.934219360351562, 3.0638973712921143), (12.868500709533691, 3.012697458267212), (16.50389862060547, 3.4246973991394043), (20.136499404907227, 4.427197456359863), (22.62929916381836, 5.538097381591797), (25.49173927307129, 6.740597248077393), (28.138639450073242, 6.202697277069092), (30.521839141845703, 5.081397533416748), (32.50313949584961, 3.3362975120544434), (33.89194107055664, 1.401397466659546), (34.47583770751953, -1.504062533378601), (33.998939514160156, -5.023182392120361), (32.99224090576172, -8.059272766113281), (32.09803771972656, -10.299802780151367), (30.182140350341797, -13.539742469787598), (27.282838821411133, -15.564172744750977), (24.113739013671875, -17.043882369995117), (21.25337028503418, -18.83869171142578), (18.06159019470215, -20.45490264892578), (14.420599937438965, -22.263202667236328), (10.502239227294922, -24.330303192138672), (7.251099586486816, -26.4215030670166), (3.651329517364502, -27.45490264892578), (0.7883395552635193, -26.945703506469727), (-1.4627604484558105, -25.224702835083008), (-3.2429604530334473, -23.575801849365234), (-5.143360614776611, -21.38580322265625), (-5.6176605224609375, -17.860652923583984), (-5.938460350036621, -15.4548921585083), (-5.556060314178467, -12.859972953796387), (-5.120860576629639, -10.299802780151367), (-4.784360408782959, -7.257342338562012), (-4.843460559844971, -4.028892517089844), (-3.7221603393554688, -0.7304625511169434), (-2.1866605281829834, 1.4138973951339722), (0.24443955719470978, 2.190197467803955)]
    right = [(6.089759349822998, -1.8552625179290771), (6.089759349822998, -1.8552625179290771), (8.982789993286133, -1.796582579612732), (12.939980506896973, -1.9238924980163574), (16.51483917236328, -1.6030025482177734), (20.14760971069336, -0.3732425570487976), (23.430938720703125, 0.49919745326042175), (25.965240478515625, 1.5015974044799805), (25.965240478515625, 1.5015974044799805), (27.96493911743164, 0.9834974408149719), (27.96493911743164, 0.9834974408149719), (29.605138778686523, -1.1794525384902954), (29.605138778686523, -1.1794525384902954), (29.706039428710938, -4.192082405090332), (28.87574005126953, -6.820742607116699), (28.10573959350586, -8.797102928161621), (26.676239013671875, -10.299802780151367), (25.072938919067383, -11.731022834777832), (22.419269561767578, -13.14719295501709), (20.26255989074707, -14.240602493286133), (14.787479400634766, -16.96703338623047), (11.020049095153809, -18.86309242248535), (7.818509578704834, -20.855302810668945), (5.429309368133545, -22.412302017211914), (3.2358596324920654, -23.007902145385742), (3.2358596324920654, -23.007902145385742), (0.9659395813941956, -21.971603393554688), (0.9659395813941956, -21.971603393554688), (-0.9300604462623596, -19.282712936401367), (-1.157760500907898, -16.07309341430664), (-1.157760500907898, -16.07309341430664), (-1.0045604705810547, -12.92978286743164), (-0.6089604496955872, -10.299802780151367), (-0.3480604290962219, -7.242682456970215), (-0.34576043486595154, -4.511722564697266), (0.7813395857810974, -2.6917724609375), (0.7813395857810974, -2.6917724609375), (0.7813395857810974, -2.6917724609375)]
    # left = left[::2]
    # right = right[::2]
    left += [(30, -17), (20, -2)]
    left = np.array([list(i) for i in left])
    right = np.array([list(i) for i in right])

    np.random.shuffle(left)
    np.random.shuffle(right)
    return left, right

def connect_close_points(points, max_distance):
    """Connect points that are within max_distance of each other."""
    G = nx.Graph()
    G.add_nodes_from(range(len(points)))

    # Compute pairwise distances
    dist_matrix = cdist(points, points)

    # Connect points closer than max_distance (excluding self-loops)
    for i in range(len(points)):
        for j in range(i+1, len(points)):
            if dist_matrix[i, j] <= max_distance:
                G.add_edge(i, j, weight=dist_matrix[i, j])

    return G

def compute_voronoi(*point_sets):
    """Compute Voronoi diagram for combined blue and yellow points."""
    combined_points = np.vstack(point_sets)
    vor = Voronoi(combined_points)
    return vor

def build_voronoi_graph(vor, blue_points, yellow_points, max_distance_to_point):
    """Build a graph from Voronoi vertices and ridges, filtering by distance to original points."""
    G = nx.Graph()
    combined_points = np.vstack((blue_points, yellow_points))

    # Add Voronoi vertices as nodes (with their positions)
    valid_vertices = []
    for i, vertex in enumerate(vor.vertices):
        # Check distance to nearest blue or yellow point
        min_dist = np.min(cdist([vertex], combined_points))
        if min_dist <= max_distance_to_point:
            G.add_node(i, pos=vertex)
            valid_vertices.append(i)

    # Add edges between Voronoi vertices (ridges)
    for ridge in vor.ridge_vertices:
        if -1 not in ridge:  # Skip infinite ridges
            u, v = ridge
            if u in valid_vertices and v in valid_vertices:
                dist = np.linalg.norm(vor.vertices[u] - vor.vertices[v])
                G.add_edge(u, v, weight=dist)

    return G

def traverse_voronoi_graph(vor_graph, initial_point, max_total_length, same_color_edges, initial_heading, blue_points, yellow_points):
    """Traverse the Voronoi graph starting from initial point, avoiding crossings with same-color edges."""
    if not vor_graph.nodes:
        return []

    # Find closest Voronoi vertex to initial point
    node_positions = nx.get_node_attributes(vor_graph, 'pos')
    nodes = list(node_positions.keys())
    positions = np.array(list(node_positions.values()))
    mask = (positions - np.array(initial_point))@np.array([[np.cos(initial_heading)], [np.sin(initial_heading)]]) > 0.0
    mask = mask.flatten()
    # positions = positions[mask]
    # nodes = np.array(nodes)[mask].tolist()
    dists = cdist([initial_point], positions)
    closest_idx = np.argmin(dists[0][mask])
    current_node = np.array(nodes)[mask][closest_idx]

    visited = set([current_node])
    path = [current_node]
    total_length = 0
    first_loop = True
    def neighbors_diff_colors(n):
        pos = node_positions[n]
        blue_dists = cdist([pos], blue_points)
        yellow_dists = cdist([pos], yellow_points)
        return abs(np.min(blue_dists)-np.min(yellow_dists)) < 0.0001

    while True:
        if first_loop:
            prod = lambda n: (node_positions[n] - node_positions[current_node]) @ np.array([[np.cos(initial_heading)], [np.sin(initial_heading)]])
            neighbors = [n for n in vor_graph.neighbors(current_node) if n not in visited and neighbors_diff_colors(n) and prod(n) > 0.0]
            first_loop = False
        else:
            neighbors = [n for n in vor_graph.neighbors(current_node) if n not in visited and neighbors_diff_colors(n)]
        # Get unvisited neighbors

        if not neighbors:
            break  # No more nodes to visit

        # Find closest neighbor
        closest_neighbor = None
        min_dist = float('inf')
        current_pos = node_positions[current_node]

        for n in neighbors:
            n_pos = node_positions[n]
            dist = np.linalg.norm(current_pos - n_pos)

            # Check if edge crosses any same-color edges
            if not crosses_any_edges(current_pos, n_pos, same_color_edges):
                if dist < min_dist:
                    min_dist = dist
                    closest_neighbor = n

        if closest_neighbor is None:
            break  # No valid neighbors

        # Check if adding this edge would exceed max length
        if total_length + min_dist > max_total_length:
            break

        # Move to the closest neighbor
        visited.add(closest_neighbor)
        path.append(closest_neighbor)
        total_length += min_dist
        current_node = closest_neighbor

    return path

def crosses_any_edges(p1, p2, edge_groups):
    """Check if line segment p1-p2 crosses any edges in the edge groups."""
    for edges in edge_groups:
        for edge in edges:
            if do_intersect(p1, p2, edge[0], edge[1]):
                return True
    return False

def do_intersect(a1, a2, b1, b2):
    """Check if line segments a1a2 and b1b2 intersect."""
    # Implementation of line segment intersection check
    def ccw(A, B, C):
        return (C[1]-A[1])*(B[0]-A[0]) > (B[1]-A[1])*(C[0]-A[0])

    return ccw(a1, b1, b2) != ccw(a2, b1, b2) and ccw(a1, a2, b1) != ccw(a1, a2, b2)

def get_ordered_points(vor_path, vor, blue_points, yellow_points, initial_pos):
    """Return ordered blue and yellow points along the path within distance threshold."""
    ordered_blue = []
    ordered_yellow = []
    # combined_points = np.vstack((blue_points, yellow_points))
    blue_mask = np.zeros(blue_points.shape[0], dtype=bool)
    yellow_mask = np.zeros(yellow_points.shape[0], dtype=bool)
    # print(blue_mask)
    blue_mask[:] = True
    yellow_mask[:] = True

    # first read to np array

    vor_path = np.array([initial_pos] + [list(vor.vertices[node]) for node in vor_path])
    # then interpolate: we need midpoints of every edge, otherwise we might skip some cones
    # since voronoi nodes are at the equidistant points we get undefined behavior based on some funny float math and tolerancing
    # vor_path = np.array([vor_path[int(i/4)] if i%4==0 else (vor_path[int(i/4)]*((i%4)/4)+vor_path[int(i/4)+1])*(((4-(i%4)))/4) for i in range(4*(len(vor_path)-1))])
    vor_path = np.array([vor_path[int(i/2)] if i%2==0 else (vor_path[int(i/2)]+vor_path[int(i/2)+1])/2 for i in range(2*len(vor_path)-1)])
    print("VOR PATH SHAPE", vor_path.shape)
    for voronoi_point in vor_path:

        # print(node)
        # voronoi_point = vor.vertices[node]
        # Find closest points within threshold
        blue_dists = cdist([voronoi_point], blue_points)
        yellow_dists = cdist([voronoi_point], yellow_points)
        if np.any(blue_mask):
            nearest_blue = np.argmin(blue_dists[0])
            if blue_mask[nearest_blue]:
                ordered_blue.append(blue_points[nearest_blue])
                blue_mask[nearest_blue] = False
        if np.any(yellow_mask):
            nearest_yellow = np.argmin(yellow_dists[0])
            if yellow_mask[nearest_yellow]:
                ordered_yellow.append(yellow_points[nearest_yellow])
                yellow_mask[nearest_yellow] = False
        if settings.MAKE_DEBUG_PLOTS:
            print(f'point: {voronoi_point.flatten()}')
            print(f'\tclosest blue: {blue_points[nearest_blue]}')
            print(f'\tclosest yellow: {yellow_points[nearest_yellow]}')

    return ordered_blue, ordered_yellow

def evenly_spaced_points(points, n):
    """
    Returns n points evenly spaced along a line string defined by input points.

    Args:
        points: List/array of (x,y) coordinates defining the line string
        n: Number of evenly spaced points to return

    Returns:
        Array of shape (n, 2) containing the evenly spaced points
    """
    if len(points)==1:
        return np.array([list(points[0])]*n)
    # Convert to numpy array if not already
    points = np.asarray(points)

    # Calculate cumulative distance along the path
    distances = np.cumsum(np.sqrt(np.sum(np.diff(points, axis=0)**2, axis=1)))
    distances = np.insert(distances, 0, 0)  # Add 0 at start

    # Normalize distances to [0, 1]
    norm_distances = distances / distances[-1]

    # Create interpolation functions for x and y coordinates
    fx = interp1d(norm_distances, points[:, 0], kind='linear')
    fy = interp1d(norm_distances, points[:, 1], kind='linear')

    # Generate evenly spaced distances
    evenly_spaced = np.linspace(0, 1, n, endpoint=True)

    # Interpolate x and y coordinates
    x_new = fx(evenly_spaced)
    y_new = fy(evenly_spaced)

    return np.column_stack((x_new, y_new))

def make_pairs(n, ordered_blue, ordered_yellow, vor_path, vor, initial_pos):
    center = evenly_spaced_points([initial_pos] + [list(vor.vertices[node]) for node in vor_path], n)
    blue = evenly_spaced_points(ordered_blue, 10*n)
    yellow = evenly_spaced_points(ordered_yellow, 10*n)
    blue_out = []
    yellow_out = []
    blue_prev_idx = 0
    yellow_prev_idx = 0
    # print(blue.shape, yellow.shape)
    for idx, p in enumerate(center):
        n_to_go = 10*n-(n-idx) # ensures there are always enough left for the remaining states

        blue_idx = np.argmin(np.linalg.norm(blue[blue_prev_idx:n_to_go]-p, axis=1))
        # print(f'index array (blue): {blue_idx}')
        blue_idx += blue_prev_idx
        blue_out.append(blue[blue_idx])
        blue_prev_idx = blue_idx+1

        yellow_idx = np.argmin(np.linalg.norm(yellow[yellow_prev_idx:n_to_go]-p, axis=1))
        # print(f'index array (yellow): {yellow_idx}')
        yellow_idx += yellow_prev_idx
        yellow_out.append(yellow[yellow_idx])
        yellow_prev_idx = yellow_idx+1
        # print(idx, blue_idx, yellow_idx)
    return np.array(blue_out), np.array(yellow_out)

def plot_results(blue_points, yellow_points, blue_edges, yellow_edges, vor, voronoi_path):
    """Plot the points, edges, Voronoi diagram, and traversal path."""
    # plt.figure(figsize=(10, 10))
    # Plot blue points and edges
    ax.scatter(blue_points[:, 0], blue_points[:, 1], c='blue')
    for edge in blue_edges:
        ax.plot([blue_points[edge[0], 0], blue_points[edge[1], 0]],
                 [blue_points[edge[0], 1], blue_points[edge[1], 1]], 'b-')

    # Plot yellow points and edges
    ax.scatter(yellow_points[:, 0], yellow_points[:, 1], c='yellow')
    for edge in yellow_edges:
        plt.plot([yellow_points[edge[0], 0], yellow_points[edge[1], 0]],
                 [yellow_points[edge[0], 1], yellow_points[edge[1], 1]], 'y-')

    # Plot Voronoi diagram
    voronoi_plot_2d(vor, ax=plt.gca(), show_vertices=False, line_colors='gray', line_width=1, line_alpha=0.5)

    # Plot Voronoi traversal path
    if voronoi_path:
        path_pos = [vor.vertices[node] for node in voronoi_path]
        path_x, path_y = zip(*path_pos)
        ax.plot(path_x, path_y, 'r-', linewidth=2)
        ax.scatter([path_pos[0][0]], [path_pos[0][1]], c='green', marker='o', s=100)
    ax.legend()
    # ax.set_title("MEXICO (Mark's (EXtended) Intuitive Cone Ordering)")
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.grid(True)
    # plt.show(block=False)
    # fig.tight_layout()
    fig.canvas.draw()
    fig.canvas.flush_events()
    plt.pause(0.05)

def cone_ordering(msg, state: list[float]):
    # print(msg)
    state = np.array(state)
    left, right = (
        np.array([list(msg.left_cones_x), list(msg.left_cones_y)]).T,
        np.array([list(msg.right_cones_x), list(msg.right_cones_y)]).T,
    )
    lmask = np.zeros(left.shape[0], dtype=bool)
    rmask = np.zeros(right.shape[0], dtype=bool)
    for idx, i in enumerate(left):
        dists = np.linalg.norm(i-right, axis=1)
        mindex = np.argmin(dists)
        if dists[mindex] < settings.ELIMINATE_SAME_COLOR_CONES_DIST:
            rmask[mindex] = True
            lmask[idx] = True
    mystery = left[lmask]
    left = left[np.logical_not(lmask)]
    right = right[np.logical_not(rmask)]

    l_graph = connect_close_points(left, settings.MAX_SAME_COLOR_DIST)
    r_graph = connect_close_points(right, settings.MAX_SAME_COLOR_DIST)

    # Get edges for visualization and crossing check
    l_edges = [edge for edge in l_graph.edges()]
    r_edges = [edge for edge in r_graph.edges()]

    # Convert to actual coordinates for crossing check
    l_edge_coords = [(left[edge[0]], left[edge[1]]) for edge in l_edges]
    y_edge_coords = [(right[edge[0]], right[edge[1]]) for edge in r_edges]

    vor = compute_voronoi(left, right, mystery)
    vor_graph = build_voronoi_graph(vor, left, right, settings.MAX_DIST_TO_POINT)
    vor_path = traverse_voronoi_graph(vor_graph, state[0:2], settings.MAX_TOTAL_LENGTH, [l_edge_coords, y_edge_coords], state[2], left, right)

    l_ordered, r_ordered = get_ordered_points(vor_path, vor, left, right, state[0:2])
    n_left, n_right = make_pairs(settings.N, l_ordered, r_ordered, vor_path, vor, state[0:2])
    if settings.MAKE_DEBUG_PLOTS:
        ax.clear()
        ax.scatter([state[0]], [state[1]], s=10, c='purple')
        ax.plot(*zip(*n_left), color='blue', linestyle='dashed', linewidth=5)
        ax.plot(*zip(*n_right), color='yellow', linestyle='dashed', linewidth=5)
        for i, j in zip (n_left, n_right):
            ax.plot([i[0], j[0]], [i[1], j[1]])
        # Step 4: Plot results
        plot_results(left, right, l_edges, r_edges, vor, vor_path)
    return n_left, n_right



def main():
    # Parameters
    # num_blue = 38
    # num_yellow = 38
    max_same_color_distance = 5.5 # bigger than the distance between cones along the track. Smaller than 2x min track width.
    max_distance_to_point = 7.0 # bigger than min distance between cones along the track.
    max_total_length = 300.0
    initial_point = np.array([0, 0])  # Starting point for traversal
    initial_heading = 0.0
    # Generate points
    blue_points, yellow_points = generate_points(0, 0)
    blue_points = blue_points[blue_points[:, 0] > 0]
    yellow_points = yellow_points[yellow_points[:, 0] > 0]

    # Step 1: Connect points of the same color
    blue_graph = connect_close_points(blue_points, max_same_color_distance)
    yellow_graph = connect_close_points(yellow_points, max_same_color_distance)

    # Get edges for visualization and crossing check
    blue_edges = [edge for edge in blue_graph.edges()]
    yellow_edges = [edge for edge in yellow_graph.edges()]

    # Convert to actual coordinates for crossing check
    blue_edge_coords = [(blue_points[edge[0]], blue_points[edge[1]]) for edge in blue_edges]
    yellow_edge_coords = [(yellow_points[edge[0]], yellow_points[edge[1]]) for edge in yellow_edges]

    # Step 2: Compute Voronoi diagram
    vor = compute_voronoi(blue_points, yellow_points)

    # Step 3: Build and traverse Voronoi graph
    vor_graph = build_voronoi_graph(vor, blue_points, yellow_points, max_distance_to_point)
    voronoi_path = traverse_voronoi_graph(vor_graph, initial_point, max_total_length,
                                         [blue_edge_coords, yellow_edge_coords], initial_heading, blue_points, yellow_points)
    blue_ordered, yellow_ordered = get_ordered_points(voronoi_path, vor, blue_points, yellow_points, initial_point)
    n_blue, n_yellow = make_pairs(30, blue_ordered, yellow_ordered, voronoi_path, vor, initial_point)
    ax.plot(*zip(*n_blue), color='blue', linestyle='dashed', linewidth=5)
    ax.plot(*zip(*n_yellow), color='yellow', linestyle='dashed', linewidth=5)
    for i, j in zip (n_blue, n_yellow):
        ax.plot([i[0], j[0]], [i[1], j[1]]);
    # Step 4: Plot results
    plot_results(blue_points, yellow_points, blue_edges, yellow_edges, vor, voronoi_path)

if __name__ == "__main__":
    main()
    while True:
        pass
