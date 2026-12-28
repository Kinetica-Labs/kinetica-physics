/* Первый куб из чистого Си: падает на пол и ложится. */

#include <kphysics.h>

#include <stdio.h>

int main(void) {
    const kp_vec3 floor_half = {10, 0.5, 10}, floor_at = {0, -0.5, 0};
    const kp_vec3 cube_half = {0.5, 0.5, 0.5}, cube_at = {0, 3, 0};
    kp_world* world = kp_world_create(KP_EXACT);
    kp_body cube;
    int frame;

    kp_add_box(world, floor_half, 0, floor_at);
    cube = kp_add_box(world, cube_half, 1000, cube_at);
    for (frame = 0; frame < 120; ++frame)
        if (!kp_step(world, 1.0 / 60)) return fprintf(stderr, "%s\n", kp_error()), 1;

    printf("%.4f\n", kp_position(world, cube).y);
    kp_world_destroy(world);
    return 0;
}
