"""Create a hidden SDL2 desktop OpenGL context using the current environment."""

import argparse
import ctypes as ct
import json
import os
from pathlib import Path


SDL_LIB = 'libSDL2-2.0.so.0'  # Stonefish's linked SDL2 SONAME on Linux.
SDL_INIT_VIDEO = 0x20
SDL_WINDOW_OPENGL = 0x02
SDL_WINDOW_HIDDEN = 0x08
SDL_WINDOWPOS_UNDEFINED = 0x1FFF0000
SDL_GL_CONTEXT_PROFILE_CORE = 1
GL_CONTEXT_CORE_PROFILE_BIT = 1
MIN_VERSION = (4, 3)

# SDL_GLattr enum values. Match Stonefish's first window/context setup.
ATTRIBUTES = {
    'red': (0, 8), 'green': (1, 8), 'blue': (2, 8),
    'doublebuffer': (5, 1), 'depth': (6, 24), 'stencil': (7, 8),
    'major': (17, MIN_VERSION[0]), 'minor': (18, MIN_VERSION[1]),
    'profile': (21, SDL_GL_CONTEXT_PROFILE_CORE), 'share': (22, 1),
}


def decode(value):
    return value.decode('utf-8', errors='replace') if value else ''


def bind(obj, name, result, *args):
    function = getattr(obj, name)
    function.restype = result
    function.argtypes = args
    return function


def nvidia_renderer(vendor, renderer):
    return (vendor.casefold().startswith('nvidia') and bool(renderer.strip())
            and not any(s in renderer.casefold() for s in ('llvmpipe', 'softpipe', 'software rasterizer')))


def query_context(width, height):
    sdl = ct.CDLL(SDL_LIB)
    error = bind(sdl, 'SDL_GetError', ct.c_char_p)
    init = bind(sdl, 'SDL_Init', ct.c_int, ct.c_uint32)
    quit_sdl = bind(sdl, 'SDL_Quit', None)
    set_attr = bind(sdl, 'SDL_GL_SetAttribute', ct.c_int, ct.c_int, ct.c_int)
    current_driver = bind(sdl, 'SDL_GetCurrentVideoDriver', ct.c_char_p)
    create_window = bind(sdl, 'SDL_CreateWindow', ct.c_void_p,
                         ct.c_char_p, ct.c_int, ct.c_int, ct.c_int, ct.c_int, ct.c_uint32)
    destroy_window = bind(sdl, 'SDL_DestroyWindow', None, ct.c_void_p)
    create_context = bind(sdl, 'SDL_GL_CreateContext', ct.c_void_p, ct.c_void_p)
    delete_context = bind(sdl, 'SDL_GL_DeleteContext', None, ct.c_void_p)
    make_current = bind(sdl, 'SDL_GL_MakeCurrent', ct.c_int, ct.c_void_p, ct.c_void_p)
    get_gl_proc = bind(sdl, 'SDL_GL_GetProcAddress', ct.c_void_p, ct.c_char_p)

    class SDLVersion(ct.Structure):
        _fields_ = [('major', ct.c_uint8), ('minor', ct.c_uint8), ('patch', ct.c_uint8)]

    get_version = bind(sdl, 'SDL_GetVersion', None, ct.POINTER(SDLVersion))
    version = SDLVersion()
    get_version(ct.byref(version))

    def failure(action):
        return RuntimeError(f'{action}: {decode(error()) or "no SDL error reported"}')

    def gl_func(name, result, *args):
        addr = get_gl_proc(name.encode('ascii'))
        if not addr:
            raise failure(name)
        return ct.CFUNCTYPE(result, *args)(addr)

    window = ctx = None
    try:
        if init(SDL_INIT_VIDEO) < 0:
            raise failure('SDL_Init(SDL_INIT_VIDEO)')
        for name, (attribute, value) in ATTRIBUTES.items():
            if set_attr(attribute, value) < 0:
                raise failure(f'SDL_GL_SetAttribute({name})')
        window = create_window(b'Stonefish OpenGL preflight', SDL_WINDOWPOS_UNDEFINED,
                               SDL_WINDOWPOS_UNDEFINED, width, height, SDL_WINDOW_OPENGL | SDL_WINDOW_HIDDEN)
        if not window:
            raise failure('SDL_CreateWindow')
        ctx = create_context(window)
        if not ctx or make_current(window, ctx) < 0:
            raise failure('SDL OpenGL context creation or activation')

        get_string = gl_func('glGetString', ct.c_char_p, ct.c_uint)
        strings = {name: decode(get_string(token)) for name, token in
                   (('vendor', 0x1F00), ('renderer', 0x1F01), ('version', 0x1F02))}
        if not all(strings.values()):
            raise RuntimeError('OpenGL vendor, renderer and version must all be readable')
        get_integer = gl_func('glGetIntegerv', None, ct.c_uint, ct.POINTER(ct.c_int))

        def integer(token):
            value = ct.c_int()
            get_integer(token, ct.byref(value))
            return value.value

        return dict(sdl_driver=decode(current_driver()),
                    sdl_version=f'{version.major}.{version.minor}.{version.patch}',
                    major=integer(0x821B), minor=integer(0x821C),
                    core_profile=bool(integer(0x9126) & GL_CONTEXT_CORE_PROFILE_BIT), **strings)
    finally:
        if ctx:
            delete_context(ctx)
        if window:
            destroy_window(window)
        quit_sdl()


def probe(width=640, height=480, require_nvidia=False):
    issues = []
    actual = {}
    try:
        actual = query_context(width, height)
    except (OSError, RuntimeError, AttributeError) as exc:
        issues.append(str(exc))
    hardware_nvidia = nvidia_renderer(actual.get('vendor', ''), actual.get('renderer', ''))
    if actual and (not actual['sdl_driver'] or not actual['core_profile']
                   or (actual['major'], actual['minor']) < MIN_VERSION):
        issues.append('SDL did not create a verified OpenGL 4.3 or newer desktop core context')
    if require_nvidia and not hardware_nvidia:
        issues.append('SDL rendering is not on a verified NVIDIA context')
    return dict(passed=not issues, issues=issues, nvidia_context=hardware_nvidia,
                required_version=list(MIN_VERSION), require_nvidia=require_nvidia,
                display=os.environ.get('DISPLAY'), requested_sdl_driver=os.environ.get('SDL_VIDEODRIVER'),
                window=[width, height], opengl=actual,
                scope='Hidden SDL2 context only. Not a Stonefish execution or timing test.')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--require-nvidia', action='store_true')
    cli.add_argument('--width', type=int, default=640)
    cli.add_argument('--height', type=int, default=480)
    cli.add_argument('--out', type=Path)
    args = cli.parse_args()
    if not (0 < args.width <= 32768 and 0 < args.height <= 32768):
        cli.error('width and height must be positive and no greater than 32768')
    result = probe(args.width, args.height, args.require_nvidia)
    payload = json.dumps(result, indent=2) + '\n'
    if args.out:
        try:
            with args.out.open('x') as out:
                out.write(payload)
        except OSError as exc:
            cli.error(str(exc))
    print(payload, end='')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
