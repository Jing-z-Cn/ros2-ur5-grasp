"""Generate a pick-and-place path in world coordinates, in meters."""


def plan_waypoints(pick, place, clearance):
    above_pick = [pick[0], pick[1], pick[2] + clearance]
    above_place = [place[0], place[1], place[2] + clearance]

    return [
        above_pick,          # Approach: above the pick position
        list(pick),          # Descend: to the pick position
        above_pick.copy(),   # Lift: above the pick position
        above_place,         # Transfer: above the place position
        list(place),         # Place: at the place position
        above_place.copy(),  # Retreat: above the place position
    ]