import json
import math
import random
import requests
from flask import Flask, render_template, request, jsonify

app = Flask(__name__)

# --- Ortak (Common) Fonksiyonlar ---
def calculate_distance(p1, p2):
    # Öklid mesafesi (Tesis Yerleşimi için)
    return math.sqrt((p1['x'] - p2['x'])**2 + (p1['y'] - p2['y'])**2)

def calculate_fitness(cost):
    if cost >= 0:
        return 1 / (1 + cost)
    else:
        return 1 + abs(cost)

def apply_bounds(val, min_val, max_val):
    return max(min_val, min(val, max_val))

# --- Problem 1: Tesis Yerleşimi Problemi ---
def calculate_facility_cost(solution, data_points):
    sol_point = {'x': solution[0], 'y': solution[1]}
    total_cost = 0
    for p in data_points:
        total_cost += calculate_distance(sol_point, p)
    return total_cost

def get_random_solution_facility(bounds):
    x = random.uniform(bounds['x_min'], bounds['x_max'])
    y = random.uniform(bounds['y_min'], bounds['y_max'])
    return [x, y]

def run_abc_facility(data_points, pop_size, max_iter, limit):
    if not data_points: return None
    
    x_coords = [p['x'] for p in data_points]
    y_coords = [p['y'] for p in data_points]
    bounds = {
        'x_min': min(x_coords) - 10, 'x_max': max(x_coords) + 10,
        'y_min': min(y_coords) - 10, 'y_max': max(y_coords) + 10
    }
    
    employed_bees = pop_size // 2
    onlooker_bees = pop_size // 2
    
    population = [get_random_solution_facility(bounds) for _ in range(employed_bees)]
    costs = [calculate_facility_cost(sol, data_points) for sol in population]
    fitness = [calculate_fitness(c) for c in costs]
    trials = [0] * employed_bees
    
    global_best_sol = population[0].copy()
    global_best_cost = costs[0]
    
    for i in range(employed_bees):
        if costs[i] < global_best_cost:
            global_best_cost = costs[i]
            global_best_sol = population[i].copy()
            
    convergence = []
    
    for iteration in range(max_iter):
        for i in range(employed_bees):
            k = i
            while k == i: k = random.randint(0, employed_bees - 1)
            j = random.randint(0, 1)
            phi = random.uniform(-1, 1)
            
            v = population[i].copy()
            v[j] = population[i][j] + phi * (population[i][j] - population[k][j])
            v[j] = apply_bounds(v[j], bounds['x_min'] if j==0 else bounds['y_min'], bounds['x_max'] if j==0 else bounds['y_max'])
                
            v_cost = calculate_facility_cost(v, data_points)
            v_fit = calculate_fitness(v_cost)
            
            if v_fit > fitness[i]:
                population[i] = v
                costs[i] = v_cost
                fitness[i] = v_fit
                trials[i] = 0
            else: trials[i] += 1
                
        sum_fit = sum(fitness)
        probs = [1.0/employed_bees]*employed_bees if sum_fit == 0 else [f / sum_fit for f in fitness]
            
        t = i = 0
        while t < onlooker_bees:
            if random.uniform(0, 1) < probs[i]:
                k = i
                while k == i: k = random.randint(0, employed_bees - 1)
                j = random.randint(0, 1)
                phi = random.uniform(-1, 1)
                
                v = population[i].copy()
                v[j] = population[i][j] + phi * (population[i][j] - population[k][j])
                v[j] = apply_bounds(v[j], bounds['x_min'] if j==0 else bounds['y_min'], bounds['x_max'] if j==0 else bounds['y_max'])
                    
                v_cost = calculate_facility_cost(v, data_points)
                v_fit = calculate_fitness(v_cost)
                
                if v_fit > fitness[i]:
                    population[i] = v
                    costs[i] = v_cost
                    fitness[i] = v_fit
                    trials[i] = 0
                else: trials[i] += 1
                t += 1
            i = (i + 1) % employed_bees
            
        for i in range(employed_bees):
            if trials[i] >= limit:
                population[i] = get_random_solution_facility(bounds)
                costs[i] = calculate_facility_cost(population[i], data_points)
                fitness[i] = calculate_fitness(costs[i])
                trials[i] = 0
                
        for i in range(employed_bees):
            if costs[i] < global_best_cost:
                global_best_cost = costs[i]
                global_best_sol = population[i].copy()
                
        convergence.append(global_best_cost)
        
    return {'best_solution': global_best_sol, 'best_cost': global_best_cost, 'convergence': convergence}

# --- Problem 2: Gezgin Satıcı Problemi (TSP) - OSRM Distance Matrix ---
def get_osrm_distance_matrix(points):
    # OSRM format: lng,lat;lng,lat
    coords_str = ";".join([f"{p['lng']},{p['lat']}" for p in points])
    url = f"http://router.project-osrm.org/table/v1/driving/{coords_str}?annotations=distance"
    
    try:
        response = requests.get(url, timeout=10)
        if response.status_code == 200:
            data = response.json()
            if data['code'] == 'Ok':
                return data['distances'] # 2D matrix in meters
    except Exception as e:
        pass
    raise Exception("OSRM Mesafe matrisi alınamadı. Harita üzerinde noktaların kara yolu bağlantısı olduğundan emin olun veya API sınırı aşılmış olabilir.")

def calculate_tsp_cost_matrix(solution, distance_matrix):
    order = sorted(range(len(solution)), key=lambda k: solution[k])
    total_distance = 0
    num_points = len(distance_matrix)
    for i in range(num_points):
        from_idx = order[i]
        to_idx = order[(i + 1) % num_points]
        total_distance += distance_matrix[from_idx][to_idx]
    return total_distance

def get_random_solution_tsp(dim):
    return [random.uniform(0.0, 1.0) for _ in range(dim)]

def run_abc_tsp(points, pop_size, max_iter, limit):
    if not points or len(points) < 2: return None
        
    dim = len(points)
    
    # Get Real Road Distance Matrix
    distance_matrix = get_osrm_distance_matrix(points)
    
    employed_bees = pop_size // 2
    onlooker_bees = pop_size // 2
    
    population = [get_random_solution_tsp(dim) for _ in range(employed_bees)]
    costs = [calculate_tsp_cost_matrix(sol, distance_matrix) for sol in population]
    fitness = [calculate_fitness(c) for c in costs]
    trials = [0] * employed_bees
    
    global_best_sol = population[0].copy()
    global_best_cost = costs[0]
    
    for i in range(employed_bees):
        if costs[i] < global_best_cost:
            global_best_cost = costs[i]
            global_best_sol = population[i].copy()
            
    for iteration in range(max_iter):
        for i in range(employed_bees):
            k = i
            while k == i: k = random.randint(0, employed_bees - 1)
            j = random.randint(0, dim - 1)
            phi = random.uniform(-1, 1)
            
            v = population[i].copy()
            v[j] = population[i][j] + phi * (population[i][j] - population[k][j])
            v[j] = apply_bounds(v[j], 0.0, 1.0)
            
            v_cost = calculate_tsp_cost_matrix(v, distance_matrix)
            v_fit = calculate_fitness(v_cost)
            
            if v_fit > fitness[i]:
                population[i] = v
                costs[i] = v_cost
                fitness[i] = v_fit
                trials[i] = 0
            else: trials[i] += 1
                
        sum_fit = sum(fitness)
        probs = [1.0/employed_bees]*employed_bees if sum_fit == 0 else [f / sum_fit for f in fitness]
            
        t = i = 0
        while t < onlooker_bees:
            if random.uniform(0, 1) < probs[i]:
                k = i
                while k == i: k = random.randint(0, employed_bees - 1)
                j = random.randint(0, dim - 1)
                phi = random.uniform(-1, 1)
                
                v = population[i].copy()
                v[j] = population[i][j] + phi * (population[i][j] - population[k][j])
                v[j] = apply_bounds(v[j], 0.0, 1.0)
                
                v_cost = calculate_tsp_cost_matrix(v, distance_matrix)
                v_fit = calculate_fitness(v_cost)
                
                if v_fit > fitness[i]:
                    population[i] = v
                    costs[i] = v_cost
                    fitness[i] = v_fit
                    trials[i] = 0
                else: trials[i] += 1
                t += 1
            i = (i + 1) % employed_bees
            
        for i in range(employed_bees):
            if trials[i] >= limit:
                population[i] = get_random_solution_tsp(dim)
                costs[i] = calculate_tsp_cost_matrix(population[i], distance_matrix)
                fitness[i] = calculate_fitness(costs[i])
                trials[i] = 0
                
        for i in range(employed_bees):
            if costs[i] < global_best_cost:
                global_best_cost = costs[i]
                global_best_sol = population[i].copy()
                
    best_order = sorted(range(dim), key=lambda k: global_best_sol[k])
    ordered_points = [points[i] for i in best_order]
    
    # Convert meters to kilometers
    best_cost_km = global_best_cost / 1000.0
    
    return {'best_cost': best_cost_km, 'ordered_points': ordered_points}

# --- Flask Rotaları ---
@app.route('/')
def index():
    return render_template('index.html')

@app.route('/optimize', methods=['POST'])
def optimize():
    try:
        pop_size = int(request.form.get('pop_size', 40))
        max_iter = int(request.form.get('max_iter', 100))
        limit = int(request.form.get('limit', 20))
        
        if 'data_file' not in request.files: return jsonify({'error': 'Lütfen bir dosya yükleyin.'}), 400
        file = request.files['data_file']
        if file.filename == '': return jsonify({'error': 'Lütfen bir dosya seçin.'}), 400
            
        data_points = json.loads(file.read().decode('utf-8'))
        result = run_abc_facility(data_points, pop_size, max_iter, limit)
        
        return jsonify({'best_solution': result['best_solution'], 'best_cost': result['best_cost'], 'convergence': result['convergence'], 'data_points': data_points})
    except Exception as e: return jsonify({'error': str(e)}), 500

@app.route('/optimize_tsp', methods=['POST'])
def optimize_tsp():
    try:
        data = request.json
        pop_size = int(data.get('pop_size', 40))
        max_iter = int(data.get('max_iter', 500))
        limit = int(data.get('limit', 50))
        points = data.get('points', [])
        
        if len(points) < 3: return jsonify({'error': 'En az 3 nokta gönderilmelidir.'}), 400
            
        result = run_abc_tsp(points, pop_size, max_iter, limit)
        return jsonify({'best_cost': result['best_cost'], 'ordered_points': result['ordered_points']})
    except Exception as e: return jsonify({'error': str(e)}), 500

if __name__ == '__main__':
    app.run(debug=True)
