from visualization.camera import Camera


def test_world_to_screen():
    camera = Camera(
        screen_width=1280,
        screen_height=720,
        pixels_per_meter=10,
        x=0,
        y=0
    )

    assert camera.world_to_screen(0, 0) == (640, 360)
    assert camera.world_to_screen(10, 10) == (740, 260)
    assert camera.world_to_screen(-10, -10) == (540, 460)

    print("PASS: World to screen conversion")


def test_screen_to_world():
    camera = Camera(
        screen_width=1280,
        screen_height=720,
        pixels_per_meter=10,
        x=0,
        y=0
    )

    world = camera.screen_to_world(740, 260)

    assert abs(world[0] - 10) < 1e-9
    assert abs(world[1] - 10) < 1e-9

    print("PASS: Screen to world conversion")


def test_camera_follow():
    camera = Camera(
        x=0,
        y=0,
        follow_smoothing=0.5
    )

    camera.follow(10, 20)

    assert camera.x == 5
    assert camera.y == 10

    camera.follow(10, 20, immediate=True)

    assert camera.x == 10
    assert camera.y == 20

    print("PASS: Camera tracking")


def test_zoom():
    camera = Camera()

    camera.set_zoom(15)
    assert camera.pixels_per_meter == 15

    camera.zoom_in(5)
    assert camera.pixels_per_meter == 20

    camera.zoom_out(5)
    assert camera.pixels_per_meter == 15

    camera.set_zoom(100)
    assert camera.pixels_per_meter == camera.max_zoom

    print("PASS: Camera zoom")


if __name__ == "__main__":
    test_world_to_screen()
    test_screen_to_world()
    test_camera_follow()
    test_zoom()

    print("\nALL CAMERA TESTS PASSED")