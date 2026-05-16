import sys
import time

try:
    import pygame
except ImportError:
    print("pygame is not installed.")
    print("Install it with: pip install pygame")
    sys.exit(1)


def main():
    pygame.init()
    pygame.joystick.init()

    count = pygame.joystick.get_count()
    if count == 0:
        print("No joystick detected.")
        sys.exit(1)

    joystick = pygame.joystick.Joystick(0)
    joystick.init()

    print(f"Detected joystick: {joystick.get_name()}")
    print(f"Axes: {joystick.get_numaxes()}")
    print(f"Buttons: {joystick.get_numbuttons()}")
    print(f"Hats: {joystick.get_numhats()}")
    print("Move sticks or toggle switches. Press Ctrl-C to quit.")

    try:
        while True:
            pygame.event.pump()
            axes = [round(joystick.get_axis(i), 3) for i in range(joystick.get_numaxes())]
            buttons = [joystick.get_button(i) for i in range(joystick.get_numbuttons())]
            hats = [joystick.get_hat(i) for i in range(joystick.get_numhats())]
            print(f"axes={axes} buttons={buttons} hats={hats}", end="\r", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\nDone.")
    finally:
        joystick.quit()
        pygame.joystick.quit()
        pygame.quit()


if __name__ == "__main__":
    main()
