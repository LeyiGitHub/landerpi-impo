"""Metric tabletop model and fixed-heading Mecanum route previews."""
import heapq
import json
import math
from pathlib import Path

MAP_PATH = Path(__file__).with_name("tabletop-home.json")


def load_map():
    model = json.loads(MAP_PATH.read_text())
    if model["units"] != "m" or model["table"]["width"] <= 0 or model["table"]["length"] <= 0:
        raise ValueError("invalid_tabletop_map")
    return model


def footprint(model, carrying):
    envelope = model["robot_envelope"]
    extension = envelope.get("carrying_extension_m") if carrying else None
    width = envelope["body_width_m"] + 2*envelope["margin"]
    length = envelope["body_length_m"] + 2*envelope["margin"]
    if extension:
        width += 2*extension["side"]
        length += extension["front"]+extension["rear"]
    return width,length


def free_pose(model, point, carrying, heading_deg=0):
    """Check the padded body rectangle. Heading zero faces along table +y."""
    width,length = footprint(model,carrying)
    angle = math.radians(heading_deg)
    c,s = math.cos(angle), math.sin(angle)
    corners = [(point[0]+c*x-s*y, point[1]+s*x+c*y)
               for x,y in ((-width/2,-length/2),(width/2,-length/2),
                           (width/2,length/2),(-width/2,length/2))]
    table = model["table"]
    inset = table["edge_inset"]
    if any(not (inset <= x <= table["width"]-inset and inset <= y <= table["length"]-inset)
           for x,y in corners):
        return False
    # Separating-axis test, including rotated body edges.
    axes = ((1,0),(0,1),(c,s),(-s,c))
    for obstacle in model["obstacles"]:
        left,bottom,right,top = obstacle["bounds"]
        box = ((left,bottom),(right,bottom),(right,top),(left,top))
        separated = False
        for ax,ay in axes:
            body_values = [x*ax+y*ay for x,y in corners]
            box_values = [x*ax+y*ay for x,y in box]
            if max(body_values) < min(box_values) or max(box_values) < min(body_values):
                separated = True
                break
        if not separated:
            return False
    return True


def route(model, start, goal, carrying):
    """Preview translations at a fixed heading; check intermediate poses."""
    resolution = .02
    if not all(free_pose(model,p,carrying) for p in (start,goal)):
        return None
    origin = tuple(round(v/resolution) for v in start)
    target = tuple(round(v/resolution) for v in goal)
    def point(cell):
        return (cell[0]*resolution,cell[1]*resolution)
    def segment_clear(a,b):
        return all(free_pose(model,(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t),carrying)
                   for t in (0,.25,.5,.75,1))
    if not segment_clear(start,point(origin)) or not segment_clear(point(target),goal):
        return None
    queue = [(0,origin)]
    previous = {origin:None}
    costs = {origin:0}
    while queue:
        _,current = heapq.heappop(queue)
        if current==target:
            cells = []
            while current is not None:
                cells.append(point(current))
                current = previous[current]
            return [list(start)]+[list(p) for p in reversed(cells)]+[list(goal)]
        for dx,dy in ((0,1),(0,-1),(1,0),(-1,0)):
            candidate = (current[0]+dx,current[1]+dy)
            if not segment_clear(point(current),point(candidate)):
                continue
            cost = costs[current]+1
            if cost >= costs.get(candidate,math.inf):
                continue
            costs[candidate] = cost
            previous[candidate] = current
            estimate = cost+abs(candidate[0]-target[0])+abs(candidate[1]-target[1])
            heapq.heappush(queue,(estimate,candidate))
    return None


def transport_plan(model, source_id, destination_id, color):
    rooms = {r["id"]:r for r in model["rooms"]}
    if source_id not in rooms or destination_id not in rooms:
        raise ValueError("unknown_room")
    if source_id==destination_id or color not in ("red","green","blue"):
        raise ValueError("invalid_transport_task")
    source,destination = rooms[source_id],rooms[destination_id]
    width,length = footprint(model,True)
    corridor_width = model["corridor"]["width_m"]
    door_width = min(source["entrance_width_m"],destination["entrance_width_m"])
    width_fits = width <= min(corridor_width,door_width)+1e-9
    path = route(model,source["approach"],destination["approach"],True) if width_fits else None
    blockers = list(model["calibration_required"]) if not model["geometry_confirmed"] else []
    if model["localization"]["status"] != "localized":
        blockers.append("小车已按用户描述登记入口锚点，但精确坐标及行驶中的位姿跟踪尚未校准" if model["localization"]["status"]=="manually_initialized" else "小车尚未在桌面坐标系完成定位")
    if not source["handover_confirmed"] or not destination["handover_confirmed"]:
        blockers.append("取放区及对应停车朝向尚未确认")
    carrying_verified = model["robot_envelope"].get("carrying_extension_m") is not None
    if not carrying_verified:
        blockers.append("当前路径按实测车身矩形预演，夹臂和持物外伸尚未核对")
    if not width_fits:
        blockers.append("车身轮廓含余量超过过道或门口净宽")
    if path is None and width_fits:
        blockers.append("当前估算障碍下没有可通行路径")
    return {
        "status":"preview_only", "execution_ready":False,
        "source":source, "destination":destination, "color":color,
        "waypoints_m":path or [],
        "route_length_m":round(sum(math.dist(a,b) for a,b in zip(path,path[1:])),2) if path else None,
        "heading_from_table_y_deg":0,
        "route_motion":"fixed_heading_mecanum_translations",
        "steps":["定位并前往来源房间入口","重新识别并夹取指定方块","核对持物与定位",
                 "按持物轮廓驶向目的地","在确认的取放区放下并核对"],
        "blockers":blockers,
        "clearance_check":{"model":"measured_body_rectangle","required_width_m":round(width,3),
                           "required_length_m":round(length,3),
                           "turn_swept_diameter_m":round(math.hypot(width,length),3),
                           "corridor_width_m":corridor_width,"entrance_width_m":door_width,
                           "body_fits":width_fits,"carrying_envelope_verified":carrying_verified,
                           "carrying_extent_source":model["robot_envelope"].get("carrying_extension_source","unmeasured")},
        "execution_policy":model.get("navigation_policy",{}),
        "distance_reference":"table_origin","motion_executed":False
    }
