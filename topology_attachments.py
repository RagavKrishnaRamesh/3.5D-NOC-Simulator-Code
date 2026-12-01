"""2.5D chiplet attachment genes and their physical coordinates."""


def chiplet_attach_routers(chip, gene, plane_size):
    """Read the ordered per-chiplet routers; legacy genes use bottom-right."""
    count = int(chip["no_routers"]) // plane_size
    values = gene[2] if len(gene) > 2 else [plane_size - 1] * count
    if len(values) != count:
        raise ValueError("Expected one base attachment router per 2D chiplet")
    return [int(value) % plane_size for value in values]


def repair_chiplet_attachments(state, layout, plane_size):
    for chip, gene in zip(layout, state):
        if chip["type"] == "2.5d":
            routers = chiplet_attach_routers(chip, gene, plane_size)
            if len(gene) == 2:
                gene.append(routers)
            else:
                gene[2] = routers
    return state


def attachment_coordinates(spec, router, rows, cols):
    """Project the chosen chiplet router onto its local interposer footprint."""
    x, y = int(router) % cols, int(router) // cols
    origin = spec.get("footprint_origin")
    if origin is None:
        anchor = spec["attach_coord"]
        origin = (int(anchor[0]) - cols + 1, int(anchor[1]) - rows + 1)
    return (x, y), (int(origin[0]) + x, int(origin[1]) + y)


def routing_attachment(name, spec, state, rows, cols):
    complex_index, subchip_index = map(int, name[1:].split("_"))
    router = rows * cols - 1
    if state is not None:
        complexes = [gene for gene in state if len(gene) != 4]
        gene = complexes[complex_index]
        if len(gene) > 2:
            router = int(gene[2][subchip_index]) % (rows * cols)
    local, projected = attachment_coordinates(spec, router, rows, cols)
    return {"chiplet_attach_coords": local, "chiplet_to_local_interposer_vl": projected}


def serialize_chiplet_attachments(interposer, chip, gene, rows, cols):
    routers = chiplet_attach_routers(chip, gene, rows * cols)
    specs = sorted(interposer["chiplets"].values(), key=lambda spec: spec["range"][0])
    for spec, router in zip(specs, routers):
        local, projected = attachment_coordinates(spec, router, rows, cols)
        spec["footprint_origin"] = [projected[0] - local[0], projected[1] - local[1]]
        spec["attach_coord"] = list(projected)
        spec["base_attach_router"] = router
    return interposer


def move_chiplet_attachments(gene, chip, plane_size, rng, personal=None, global_best=None,
                             cognitive=0.04, social=0.02, mutation=0.10):
    """PSO guidance and exploration for each individual 2D attachment."""
    if chip["type"] != "2.5d":
        return
    values = chiplet_attach_routers(chip, gene, plane_size)
    personal_values = chiplet_attach_routers(chip, personal, plane_size) if personal else values
    global_values = chiplet_attach_routers(chip, global_best, plane_size) if global_best else values
    for index in range(len(values)):
        if rng.random() < cognitive:
            values[index] = personal_values[index]
        if global_best is not None and rng.random() < social:
            values[index] = global_values[index]
        if rng.random() < mutation:
            values[index] = rng.randrange(plane_size)
    if len(gene) == 2:
        gene.append(values)
    else:
        gene[2] = values


def mutate_chiplet_attachment(gene, chip, plane_size, rng):
    """Choose a chiplet attachment or the complex's global-base attachment."""
    values = chiplet_attach_routers(chip, gene, plane_size)
    index = rng.randrange(len(values) + 1)
    if index == len(values):
        gene[1] = rng.randrange(chip["interposer"]["rows"] * chip["interposer"]["cols"])
    else:
        values[index] = rng.randrange(plane_size)
    if len(gene) == 2:
        gene.append(values)
    else:
        gene[2] = values
