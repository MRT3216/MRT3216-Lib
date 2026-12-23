# API reference (Javadoc)

The API reference for the Lib is generated from the Javadoc comments in `src/main/java`. Every
class, constructor and method a robot can call has a comment, so the reference is only as good as
those comments.

## Build and read it

```
./gradlew javadoc
```

Open `build/docs/javadoc/index.html` in a browser. Packages are `org.mrt3216.lib.drive`, `vision`,
`auto`, `mechanisms`, `shooting`, `util` and `robot`; the README's table says what each one is for.
Needs JDK 25, like the rest of the build. The output is in `build/` and is not committed.

In an IDE, hover over a Lib class or method to see the same comment. A robot repo that has the Lib
at `lib/` shows them too, because the robot compiles the Lib's sources.

## Writing comments that show up

- Start every public class with one or two sentences on what it is for and when a robot uses it.
- Document public constructors and methods with `@param` for anything whose units or meaning is not
  obvious. Write units exactly (`rotations`, `meters per second`, `volts`).
- Methods that only implement an interface (`@Override`) inherit its comment; leave them bare.
- Link other classes with `{@link ...}` rather than repeating them.
- Package-private classes and `private` members do not appear in the reference.

## Publishing

Not set up yet. The reference is built locally. Putting it online (for example on GitHub Pages, or
linked from the team guides site) needs a CI workflow or repo setting change, which is Dan's call.
