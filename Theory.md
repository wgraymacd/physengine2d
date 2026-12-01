# Classical Mechanics Behind the Kinetic 2D Engine

This document explains the classical-mechanics formulas used by Kinetic 2D.
It is organized by implementation area and distinguishes equations from
ordinary vector implementation details.

Kinetic follows the following conventions:

- SI-style units: meters for distance, kilograms for mass, and seconds for time.
- +**y** points upward and counter-clockwise rotation is positive.
- Angles are in radians.
- A 2D position or vector is written
  $$
  \mathbf r=(r_x,r_y), \qquad \|\mathbf r\|=\sqrt{r_x^2+r_y^2}.
  $$
- **r** denotes position, **v** velocity, **F** force, **J** impulse,
  $\tau$ torque, $\omega$ angular velocity, and $I$ moment of inertia.
- In 2D, angular momentum and torque perpendicular to the plane are represented
  by signed scalars. Kinetic stores only the $z$-component:
  $$
  \mathbf r\times\mathbf F=(r_xF_y-r_yF_x)\,\hat{\mathbf z}.
  $$
- $\tau$, $\omega$, and angular momentum are positive for counter-clockwise
  motion.

## 1. Coordinates and Rigid-Transform Geometry

Relevant files:

- `core/include/kinetic/core/Transform2.hpp`
- `core/include/kinetic/core/Vec2.hpp`
- `core/include/kinetic/core/AABB.hpp`

### 1.1 Rotation

For a positive angle $\theta$, the rotation matrix is
$$
R(\theta)
=
\begin{pmatrix}
\cos\theta & -\sin\theta\\
\sin\theta & \cos\theta
\end{pmatrix}.
$$
Thus
$$
R(\theta)\begin{pmatrix}r_x\\r_y\end{pmatrix}
=
\begin{pmatrix}
r_x\cos\theta-r_y\sin\theta\\
r_x\sin\theta+r_y\cos\theta
\end{pmatrix}.
$$

The engine stores $(c,s)=(\cos\theta,\sin\theta)$ instead of the angle.
This avoids repeatedly evaluating trigonometric functions. The equation for a
pure rotation is $R(\theta)\mathbf r$. A rigid transform additionally places
the rotated body in world space:
$$
\mathbf r_{\text{world}}
=R(\theta)\mathbf r_{\text{body-local}}+\mathbf r_{\text{origin}}.
$$

Here:

- $\mathbf r_{\text{body-local}}$ is the position of a point relative to the
  body origin.
- $\mathbf r_{\text{origin}}$ is the body origin's position relative to the
  world origin.
- $\mathbf r_{\text{world}}$ is the resulting point's position relative to
  the world origin.

For example, a circle center at local position $(3,0)$ belongs to a body
whose origin is at world position $(10,2)$. At $\theta=90^\circ$, its world
position is $(10,2)+(0,3)=(10,5)$.

Kinetic represents this operation with `Transform2 = {p, q}`, where `p` is
$\mathbf r_{\text{origin}}$ and `q` is the rotation. `inverseTransform` subtracts `p`
before applying $R^{-1}(\theta)=R(-\theta)$:
$$
\mathbf r_{\text{local}}
=R(-\theta)(\mathbf r_{\text{world}}-\mathbf p).
$$

### 1.2 Combining Rotations

Because successive rotations compose as
$$
R(\theta_1)R(\theta_2)=R(\theta_1+\theta_2),
$$
the engine obtains a combined rotation using:
$$
c=c_1c_2-s_1s_2,\qquad s=s_1c_2+c_1s_2.
$$

These are the cosine and sine angle-addition identities. The relative
transformation of frame $b$ in frame $a$ is:
$$
T_{a}^{-1}T_b.
$$

### 1.3 Axial Vectors and Perpendicular Directions

For a body spinning about its center of mass,
$$
\mathbf v_{\text{point}}
=\mathbf v+\boldsymbol{\omega}\times\mathbf r.
$$
Here:

- $\mathbf v_{\text{point}}$ is the total world velocity of a point on the
  rigid body.
- $\mathbf v$ is the translational velocity of the body's center of mass.
- $\boldsymbol{\omega}=\omega\hat{\mathbf z}$ is the angular velocity vector:
  $\omega$ is the signed scalar angular speed, positive counter-clockwise,
  and $\hat{\mathbf z}$ points out of the 2D plane.
- $\mathbf r$ is the vector from the center of mass to the point of interest.

Since $\boldsymbol{\omega}=\omega\hat{\mathbf z}$,
$$
\boldsymbol{\omega}\times\mathbf r
=\omega(-r_y,r_x).
$$
This is the calculation behind `cross(Real s, Vec2 v)` in `Vec2.hpp`.
Normals and tangents used at contacts are ordinary 2D unit vectors, not
axial vectors.

### 1.4 Axis-Aligned Bounding Boxes

An AABB is a conservative rectangular region containing a shape:
$$
B=[x_{\min},x_{\max}]\times[y_{\min},y_{\max}].
$$
Two AABBs overlap exactly when they overlap on both coordinate axes:
$$
x_{\min,A}\le x_{\max,B}\quad\text{and}\quad
x_{\min,B}\le x_{\max,A},
$$
and similarly for $y$. AABBs are used only for broad-phase candidate
generation; they do not determine the final collision manifold.

The optional contact margin inflates every AABB by a distance $m$:
$$
x_{\min}\to x_{\min}-m,\qquad x_{\max}\to x_{\max}+m,
$$
and likewise for $y$. This creates speculative contacts before actual
penetration begins.

## 2. Rigid-Body State and Linear/Angular Momentum

Relevant files:

- `physics2d/include/kinetic/physics2d/Body.hpp`
- `physics2d/src/World.cpp`
- `physics2d/src/BodyStore.hpp`

### 2.1 Body State

For each rigid body, Kinetic tracks:

- $\mathbf r_C$: the world position of the center of mass,
- $m$: mass,
- $I_C$: moment of inertia about the center of mass,
- $\mathbf v_C$: translational velocity of the center of mass,
- $\theta$: counter-clockwise orientation,
- $\omega=\dot{\theta}$: angular velocity.

The public body transform, however, is the transform of the body origin, not
necessarily the center of mass. If $\mathbf c$ is the center of mass
in body-local coordinates,
$$
\mathbf r_C=\mathbf r_O+R(\theta)\mathbf c.
$$
Here $\mathbf r_O$ is the stored origin position and $\mathbf r_C$ is
`bodies.position`. The inverse definition is used to derive the origin from
the center of mass:
$$
\mathbf r_O=\mathbf r_C-R(\theta)\mathbf c.
$$

This is the role of `bodies.localCenter`, `syncTransform`, and
`bodies.position` in `World.cpp`.

Therefore, `BodyDef.position` and `World::setTransform(..., position, angle)`
both specify $\mathbf r_O$, the body-origin position. `World::worldCenter`
and `bodies.position` specify $\mathbf r_C$, the center-of-mass position.
At body creation, $\mathbf c=0$ until the attached shapes are processed,
so $\mathbf r_C=\mathbf r_O$ initially.

### 2.2 Newton-Euler Equations

The translational equation is
$$
m\dot{\mathbf v}=\mathbf F_{\text{gravity}}+\mathbf F_{\text{applied}}
+\mathbf F_{\text{contact}}.
$$
Using the inverse mass,
$$
\dot{\mathbf v}=m^{-1}\mathbf F.
$$

The planar rotational equation is
$$
I_C\dot{\omega}=\tau,
\qquad
\dot{\omega}=I_C^{-1}\tau.
$$
Static bodies have infinite mass and inertia, represented by $m^{-1}=0$ and
$I^{-1}=0$. Kinematic bodies have finite/infinite values for collision
response but are moved directly by assigned velocity.

## 3. Mass, Center of Mass, and Moment of Inertia

Relevant files:

- `physics2d/src/Geometry.cpp`
- `physics2d/include/kinetic/physics2d/Geometry.hpp`
- `physics2d/src/World.cpp`
- `tests/physics2d_tests.cpp`

### 3.1 Uniform Two-Dimensional Density

For a general shape, the mass of a small area element is
$$
dm=\rho(\mathbf r)\,dA.
$$
Therefore the total mass is
$$
m=\int_A dm=\int_A\rho(\mathbf r)\,dA.
$$
The general center-of-mass formula is
$$
\mathbf r_C
=\frac{1}{m}\int_A\mathbf r\,dm
=\frac{\int_A\mathbf r\,\rho(\mathbf r)\,dA}
{\int_A\rho(\mathbf r)\,dA}.
$$

If the areal density is uniform, $\rho(\mathbf r)=\rho$ is constant. It
can therefore be factored out of both integrals:
$$
\mathbf r_C
=\frac{\rho\int_A\mathbf r\,dA}
{\rho\int_A dA}
=\frac{1}{A}\int_A\mathbf r\,dA,
\qquad
A=\int_A dA.
$$
The density-dependent mass integral also simplifies to
$$
m=\int_A\rho\,dA
=\rho\int_A dA
=\rho A,
$$
where $A$ is area in $\mathrm m^2$. Thus uniform density has no effect on the
center of mass, so $\mathbf r_C$ is the centroid of the shape.

For several shapes attached to one body:
$$
m=\sum_i m_i,\qquad
\mathbf r_C=\frac{\sum_i m_i\mathbf r_i}{\sum_i m_i}.
$$
The engine evaluates this formula in `updateMass`.

### 3.2 Parallel-Axis Theorem

If $I_C$ is the moment of inertia about a body's center of mass and
$\mathbf d$ is the displacement from that center to the origin of interest,
then
$$
I_O=I_C+m\|\mathbf d\|^2.
$$
Conversely,
$$
I_C=I_O-m\|\mathbf d\|^2.
$$

For a uniform circle of radius $r$,
$$
A=\pi r^2,\qquad m=\rho\pi r^2,\qquad I_C=\frac12mr^2.
$$
If the circle center is offset by $\mathbf d_i$, `computeMass` reports
$$
I_O=\frac12mr^2+m\|\mathbf d_i\|^2.
$$

For a centered rectangle of width $2h_x$ and height $2h_y$,
$$
I_C=\frac{m}{12}\left[(2h_x)^2+(2h_y)^2\right]
=\frac{m}{12}(w^2+h^2).
$$

### 3.3 Convex-Polygon Area and Centroid

The engine fanns a polygon from vertex $\mathbf s=\mathbf v_0$. For
each triangle formed by $\mathbf s,\mathbf v_i,\mathbf v_{i+1}$, define
$$
\mathbf e_{1,i}=\mathbf v_i-\mathbf s,\qquad
\mathbf e_{2,i}=\mathbf v_{i+1}-\mathbf s,
$$
and
$$
D=\mathbf e_{1,i}\times\mathbf e_{2,i}
=e_{1,ix}e_{2,iy}-e_{1,iy}e_{2,ix}.
$$
For counter-clockwise winding, $D>0$. The unsigned/signed triangle area is
$$
A_\triangle=\frac12D.
$$

The area of the whole polygon is the sum:
$$
A=\sum_i A_{\triangle,i}.
$$

The absolute centroid of one triangle is the average of its three vertices:
$$
\mathbf r_{\triangle,i}
=\frac{\mathbf s+\mathbf v_i+\mathbf v_{i+1}}{3}
=\mathbf s+\frac{\mathbf e_{1,i}+\mathbf e_{2,i}}{3}.
$$
The centroid relative to $\mathbf s$ is therefore:
$$
\mathbf r_{\triangle,i}-\mathbf s
=\frac{\mathbf e_{1,i}+\mathbf e_{2,i}}{3}.
$$

The polygon centroid is the area-weighted average of the triangle centroids:
$$
\mathbf r_C
=\frac{\sum_i A_{\triangle,i}\,\mathbf r_{\triangle,i}}
{\sum_i A_{\triangle,i}}
=\mathbf s+
\frac{\sum_i A_{\triangle,i}
\left(\mathbf e_{1,i}+\mathbf e_{2,i}\right)/3}
{\sum_i A_{\triangle,i}}.
$$
Equivalently, the code stores the centroid relative to $\mathbf s$ as
$$
\mathbf c
=\frac{\sum_i A_{\triangle,i}
\left(\mathbf e_{1,i}+\mathbf e_{2,i}\right)/3}
{\sum_i A_{\triangle,i}},
$$
and obtains the absolute body-local centroid with
$\mathbf r_C=\mathbf s+\mathbf c$. This matches
`center += (e1 + e2) * (triArea / 3)`, followed by `center /= area` and
`md.center = s + center`.

### 3.4 Moment of Inertia of a Triangle About a Vertex

Let triangle $i$ have vertex $\mathbf s$, and let $\mathbf e_{1,i}$ and
$\mathbf e_{2,i}$ point from $\mathbf s$ to the other two vertices. A point
inside the triangle can be parameterized as
$$
\mathbf r=u\mathbf e_{1,i}+v\mathbf e_{2,i},
\qquad u\ge0,\quad v\ge0,\quad u+v\le1.
$$
The area second moment (also called the polar moment of area) about
$\mathbf s$, before areal density is applied, is
$$
I^{(A)}_{s,i}=\int_{A_i}\|\mathbf r\|^2\,dA
=|D_i|\int_0^1\int_0^{1-u}
\left(u\mathbf e_{1,i}+v\mathbf e_{2,i}\right)^2\,dv\,du.
$$
For counter-clockwise
$D_i=\mathbf e_{1,i}\times\mathbf e_{2,i}>0$, the Jacobian of this affine
parametrization is $D_i$.

Using
$$
\int_0^1\int_0^{1-u}u^2\,dv\,du=\frac1{12},\qquad
\int_0^1\int_0^{1-u}v^2\,dv\,du=\frac1{12},
$$
and
$$
\int_0^1\int_0^{1-u}uv\,dv\,du=\frac1{24},
$$
gives
$$
I^{(A)}_{s,i}=\frac{D_i}{12}
\left(
\|\mathbf e_{1,i}\|^2+
\mathbf e_{1,i}\cdot\mathbf e_{2,i}+
\|\mathbf e_{2,i}\|^2
\right).
$$
Expanding components:
$$
I^{(A)}_{s,i}=\frac{D_i}{12}
\left[
e_{1,i,x}^2+e_{1,i,x}e_{2,i,x}+e_{2,i,x}^2
+e_{1,i,y}^2+e_{1,i,y}e_{2,i,y}+e_{2,i,y}^2
\right].
$$

### 3.5 Why the Sum is a Polygon Moment About a Vertex

The triangle moments are summed about the common reference vertex
$\mathbf s=\mathbf v_0$. The total area second moment of the polygon about
$\mathbf s$ is
$$
I^{(A)}_s=\sum_i I^{(A)}_{s,i},
$$
with areal density not yet applied. Polygon mass and density give
$$
I_s=\rho I^{(A)}_s.
$$

The polygon centroid relative to $\mathbf s$ is $\mathbf c$, while
$\mathbf r_C=\mathbf s+\mathbf c$ is the centroid in body-local coordinates.
The displacement from $\mathbf s$ to the polygon centroid is $\mathbf c$.
The polygon moment about its centroid follows from the parallel-axis theorem:
$$
I_C=I_s-m\|\mathbf c\|^2.
$$

### 3.6 Shifting a Shape Moment to the Body Origin

A polygon's $I_s$ is first computed relative to fan vertex $\mathbf s$.
The code also needs moment about the body origin and not just the polygon
centroid. Its final formula is
$$
I_O
=I_s
-m\|\mathbf c\|^2
+m\|\mathbf r_C\|^2.
$$

Here:

- $I_s$: moment about fan vertex $\mathbf s$,
- $\mathbf c$: centroid relative to $\mathbf s$,
- $\mathbf r_C$: polygon centroid relative to the body origin.

Equivalently, this shifts $I_s$ to the body origin using
$$
I_O=I_C+m\|\mathbf r_C\|^2,
$$
after $I_C=I_s-m\|\mathbf c\|^2$.

The body then combines shape moments about the body origin and shifts once
more, from that origin to the aggregate center of mass:
$$
I_C=\sum_i I_{O,i}-m\|\mathbf r_C\|^2.
$$

### 3.7 Convex Hull Construction

The engine needs convex polygons because collision formulas and normals assume
that a polygon contains no inward-facing sides. If a caller supplies a point
cloud, `makePolygon` uses Andrew's monotone-chain algorithm to construct the
smallest convex polygon containing every point.

For a sequence $(\mathbf a,\mathbf b,\mathbf c)$, calculate
$$
\left(\mathbf b-\mathbf a\right)\times
\left(\mathbf c-\mathbf b\right).
$$
With $\mathbf b-\mathbf a$ considered the incoming direction and
$\mathbf c-\mathbf b$ the outgoing direction:

- positive cross product: left/CCW turn;
- negative cross product: right/CW turn;
- zero cross product: the three points are collinear.

For example, suppose
$$
\mathbf a=(0,0),\qquad
\mathbf b=(2,0),\qquad
\mathbf c=(3,1).
$$
Then
$$
(\mathbf b-\mathbf a)\times(\mathbf c-\mathbf b)
=(2,0)\times(1,1)=2(1)-0(1)=2>0.
$$
This is a left turn. Reversing the third point:
$$
\mathbf c=(1,-1)
$$
gives
$$
(2,0)\times(-1,-1)=2(-1)-0(-1)=-2<0,
$$
which is a right turn.

The monotone-chain procedure first sorts all unique points by $x$, breaking
ties by $y$. It then constructs two chains:

1. the lower chain, processing left to right;
2. the upper chain, processing right to left.

For the lower chain, suppose the chain is building the sequence
$(\mathbf p_1,\mathbf p_2,\mathbf p_3)$. If
$\mathbf p_3$ makes a right turn or is collinear with
$\mathbf p_1,\mathbf p_2$, then $\mathbf p_2$ cannot remain in a convex
hull boundary. The algorithm removes $\mathbf p_2$ and tests the new last
three points again:
$$
\left(\mathbf p_2-\mathbf p_1\right)\times
\left(\mathbf p_3-\mathbf p_2\right)\le 0
\quad\Longrightarrow\quad
\text{pop } \mathbf p_2.
$$
The upper chain performs the same operation in the opposite direction.

For example, consider these point coordinates:
$$
(0,0),\qquad (2,0),\qquad (4,0),\qquad
(4,4),\qquad (0,4),\qquad (2,2).
$$
They are already sorted by $x$, with $(0,0)$ and $(0,4)$ first by $y$,
$(2,0)$ and $(2,2)$ next, and $(4,0)$ and $(4,4)$ last.

- $(2,0)$ lies on the lower edge from $(0,0)$ to $(4,0)$.
- $(2,2)$ lies inside the square.
- The lower-chain cross test treats $(0,0),(2,0),(4,0)$ as collinear and pops
  $(2,0)$.
- The upper chain and lower chain leave $(0,0),(4,0),(4,4),(0,4)$ as the
  boundary.

The hull is therefore a square, arranged counter-clockwise:
$$
(0,0)\rightarrow(4,0)\rightarrow(4,4)\rightarrow(0,4)\rightarrow(0,0).
$$

The implementation uses the equivalent cross product
```cpp
cross(hull[k - 1] - hull[k - 2],
      unique[i] - hull[k - 2]) <= 0
```
while building a chain. Points that produce a zero or negative cross product
are removed or skipped as described above.

After constructing the lower and upper chains, the implementation joins them
and removes the repeated endpoint. It also rejects duplicate points, fewer
than three distinct points, collinear point sets, and hulls exceeding
`kMaxPolygonVertices`.

The final polygon is counter-clockwise. Consequently, the
$(\mathbf v_{i+1}-\mathbf v_i)\times(\mathbf v_{i+2}-\mathbf v_{i+1})$
turns are positive on the retained boundary, and `computeNormals` can construct
outward normals by rotating each edge clockwise.

## 4. Force, Torque, and Impulse

Relevant files:

- `physics2d/src/World.cpp`
- `physics2d/src/ContactSolver.cpp`

### 4.1 Force at a Point

For a force applied at world point $\mathbf p_F$, the lever arm is
$$
\mathbf r=\mathbf p_F-\mathbf r_C.
$$
The torque about the center of mass is
$$
\tau_z=r_xF_y-r_yF_x
=\mathbf r\times\mathbf F.
$$

Forces are accumulated over a step and then cleared. Impulses are not forces:
an impulse $\mathbf J$ changes momentum immediately:
$$
\Delta\mathbf v=m^{-1}\mathbf J.
$$

An off-center impulse changes angular velocity through:
$$
\Delta\omega=I_C^{-1}(\mathbf r\times\mathbf J).
$$

If $\mathbf r\times\mathbf J=0$, the impulse is through the center of mass
and creates no spin.

### 4.2 Gravity

The configured gravity $\mathbf g$ is acceleration, not force. Kinetic
evaluates
$$
\mathbf a=\text{gravityScale}\times\mathbf g
+m^{-1}\mathbf F_{\text{accumulated}}
$$
and adds $\mathbf a\,dt$ to velocity.

This is semi-implicit Euler:
$$
\mathbf v_{n+1}=\mathbf v_n+\mathbf a_n dt,\qquad
\mathbf r_{n+1}=\mathbf r_n+\mathbf v_{n+1}dt.
$$
It updates velocity before position and is the first and sixth stages of
`World::step`.

### 4.3 Linear and Angular Damping

The engine uses implicit viscous damping:
$$
\mathbf v_{n+1}
=\frac{\mathbf v_n}{1+c_L dt},
\qquad
\omega_{n+1}
=\frac{\omega_n}{1+c_A dt}.
$$
Here $c_L$ is linear damping and $c_A$ is angular damping. This is called
implicit because the damping coefficient is applied to the new velocity. It
remains stable for much larger $c\,dt$ than the explicit formula
$(1-cdt)\mathbf v$.

## 5. Collision Detection

Relevant files:

- `physics2d/src/Narrowphase.cpp`
- `physics2d/src/Narrowphase.hpp`
- `physics2d/src/Broadphase.hpp`
- `physics2d/src/ContactManager.hpp`

### 5.1 Broad Phase

The broad phase uses inflated AABBs and reports only shape pairs whose boxes
overlap. It is a conservative first filter:
$$
A_{\text{shape }A}\cap A_{\text{shape }B}\ne\varnothing
\Rightarrow
\text{run narrow-phase test}.
$$
The implementation is currently brute-force $O(n^2)$, but it is sorted and
maintains a documented contract that can be replaced by an AABB tree or
sweep-and-prune.

The filter in `physics2d/include/kinetic/physics2d/Filter.hpp` is not a
mechanical law. It controls whether a pair is tested and solved.

### 5.2 Circle-Circle Collision

Let $\mathbf d=\mathbf r_B-\mathbf r_A$. The separation is
$$
s=\|\mathbf d\|- (r_A+r_B).
$$
If $s$ is negative, the circles overlap. The normal points from A to B:
$$
\hat{\mathbf n}
=\frac{\mathbf d}{\|\mathbf d\|}.
$$

The contact point is midway between the two surface points:
$$
\mathbf p
=\frac{\left(\mathbf r_A+r_A\hat{\mathbf n}\right)
+\left(\mathbf r_B-r_B\hat{\mathbf n}\right)}2.
$$
The manifold stores $s<0$ as penetration. It stores $s>0$ only within the
speculative margin.

If the centers coincide, $\mathbf d=0$ has no direction. The engine chooses
$\hat{\mathbf n}=(1,0)$ as an arbitrary deterministic normal.

### 5.3 Polygon-Circle Collision

For each polygon edge $i$, with outward unit normal $\hat{\mathbf n}_i$
and vertex $\mathbf v_i$, the signed face-plane distance is
$$
g_i=\hat{\mathbf n}_i\cdot(\mathbf c-\mathbf v_i).
$$
The greatest such value selects the face most directly facing the circle
center.

The engine classifies the circle relative to that edge:

- in the region before $\mathbf v_1$, the vertex $\mathbf v_1$ is closest;
- in the region past $\mathbf v_2$, the vertex $\mathbf v_2$ is closest;
- in the region over the edge, the closest point is the face projection.

For a vertex $\mathbf v$,
$$
s=\|\mathbf c-\mathbf v\|-r,
$$
and the normal is the unit vector from the vertex to the circle center.

For a face, the normal is the polygon face normal and
$$
s=g-r,
$$
where $g$ is the signed face distance.

These same primitive tests are reversed for circle-polygon collisions, with
the manifold normal reversed so that it remains A-to-B.

### 5.4 Separating-Axis Test for Polygons

For every polygon edge normal $\hat{\mathbf n}_i$, supported from vertex
$\mathbf v_i$, Kinetic computes how far polygon B lies in front of edge plane
$i$:
$$
s_i=\min_j\hat{\mathbf n}_i\cdot(\mathbf v_{j,B}-\mathbf v_i).
$$

The maximum $s_i$ over polygon A is the best separation candidate. If
$$
s_i>d_{\text{margin}},
$$
then a separating axis exists and the polygons do not need a contact manifold.
This test is repeated with polygon B's normals.

For convex polygons in 2D, edge normals provide all separating-axis
candidates. That is the separating-axis theorem.

### 5.5 Face-Contact Clipping

Polygon-polygon collision uses SAT only to detect separation and select a
reference face. It then:

1. chooses the incident edge most anti-parallel to the reference normal;
2. clips that incident segment to the reference face's side planes;
3. keeps clipped points whose signed distance behind the reference face is
   within the margin.

The incident edge normal selection minimizes
$$
\hat{\mathbf n}_{\text{ref}}\cdot\hat{\mathbf n}_{\text{inc}}.
$$
The minimum dot product corresponds to the most anti-parallel normal.

A segment is clipped against a line $L(\mathbf p)=\hat{\mathbf n}\cdot
\mathbf p-o=0$ with
$$
L(\mathbf p)\le0.
$$
For endpoint values $d_0$ and $d_1$, the crossing parameter is
$$
t=\frac{d_0}{d_0-d_1}.
$$
The intersection is $\mathbf p_0+t(\mathbf p_1-\mathbf p_0)$.

The contact normal always points from A toward B. The reference polygon may
be A or B depending on the feature choice, so the code reverses the normal
when B is chosen.

## 6. Contact Manifolds and Persistent Impulses

Relevant files:

- `physics2d/src/Narrowphase.hpp`
- `physics2d/src/Contact.hpp`
- `physics2d/src/ContactManager.hpp`
- `physics2d/src/ContactSolver.hpp`

The contact normal is $\hat{\mathbf n}$, pointing from body A to body B.
The signed separation $s$ is negative for penetration and positive for a
gap within the speculative margin.

The manifold stores up to two contact points. A face-face collision can
legitimately have two points, and treating them as separate constraints
provides torque and prevents tipping.

Because contact points move with the bodies, an integer feature ID identifies
the geometric point from frame to frame. `transferImpulses` copies normal and
tangent accumulated impulses only when IDs match. This is warm starting:
$$
\mathbf J_{\text{new}}\leftarrow\mathbf J_{\text{previous}}
$$
for matching features.

Persistent impulses reduce solver iterations after the first frame and help
resting bodies remain stable.

## 7. Rigid-Body Velocity at a Contact Point

For body $i$'s center of mass $\mathbf c_i$, contact point
$\mathbf p$, and lever arm
$$
\mathbf r_i=\mathbf p-\mathbf c_i,
$$
the velocity of that surface point is
$$
\mathbf v_i(\mathbf p)
=\mathbf v_i+\omega_i\hat{\mathbf z}\times\mathbf r_i.
$$

For body A and body B, the relative velocity at the contact is
$$
\mathbf v_{\text{AB}}
=\left(\mathbf v_B+\omega_B\hat{\mathbf z}\times(\mathbf p-\mathbf c_B)\right)
-\left(\mathbf v_A+\omega_A\hat{\mathbf z}\times(\mathbf p-\mathbf c_A)\right).
$$

The normal and tangent separating velocities are the scalar projections
$$
v_n=\mathbf v_{\text{AB}}\cdot\hat{\mathbf n},\qquad
v_t=\mathbf v_{\text{AB}}\cdot\hat{\mathbf t}.
$$

- $v_n<0$: bodies are approaching along the normal;
- $v_n>0$: bodies are separating;
- $v_t\ne0$: relative tangential/sliding motion exists.

The sign convention is A-to-B: the solver makes $v_n$ positive for separation.

## 8. Impulsive Constraints and Effective Mass

Relevant file: `physics2d/src/ContactSolver.cpp`

For an impulse $\mathbf J$ applied to A and $-\mathbf J$ to B,
$$
\Delta\mathbf v_A=-m_A^{-1}\mathbf J,\qquad
\Delta\mathbf v_B=+m_B^{-1}\mathbf J,
$$
$$
\Delta\omega_A=-I_A^{-1}(\mathbf r_A\times\mathbf J),\qquad
\Delta\omega_B=+I_B^{-1}(\mathbf r_B\times\mathbf J).
$$

For a direction $\hat{\mathbf d}$, an impulse is
$\mathbf J=\lambda\hat{\mathbf d}$. The change in separating velocity is
$$
\Delta v_d
=\lambda\left[
m_A^{-1}+m_B^{-1}
+I_A^{-1}(\mathbf r_A\times\hat{\mathbf d})^2
+I_B^{-1}(\mathbf r_B\times\hat{\mathbf d})^2
\right].
$$
Therefore the effective mass is
$$
M_d^{-1}
=m_A^{-1}+m_B^{-1}
+I_A^{-1}(\mathbf r_A\times\hat{\mathbf d})^2
+I_B^{-1}(\mathbf r_B\times\hat{\mathbf d})^2,
$$
and
$$
M_d=\frac1{M_d^{-1}}.
$$
The code computes this separately for the normal and tangent:
$$
M_n=\frac1{m_A^{-1}+m_B^{-1}
+I_A^{-1}(r_{Ax}n_y-r_{Ay}n_x)^2
+I_B^{-1}(r_{Bx}n_y-r_{By}n_x)^2},
$$
$$
M_t=\frac1{m_A^{-1}+m_B^{-1}
+I_A^{-1}(r_{Ax}t_y-r_{Ay}t_x)^2
+I_B^{-1}(r_{Bx}t_y-r_{By}t_x)^2}.
$$

The impulse needed to change a relative normal velocity from $v_n$ to target
$v_{\text{target}}$ is
$$
\lambda=M_n(v_{\text{target}}-v_n).
$$

## 9. Normal Impulses, Restitution, and Position Bias

### 9.1 Unilateral Normal Constraint

A solid contact cannot exert a negative (pulling) normal impulse. Therefore
the accumulated normal impulse is clamped:
$$
J_n^{k+1}=\max(0,J_n^k+\lambda).
$$
The solver repeatedly computes $\lambda$ and applies it to both bodies.

### 9.2 Restitution

The coefficient of restitution $e$ describes normal relative velocity after
an impact:
$$
v_n^+=-e\,v_n^-.
$$

The engine imposes restitution only for an approaching collision:
$$
v_n<0,\qquad -v_n>\text{restitution threshold}.
$$
Its restitution target is
$$
b_e=-e\,v_n.
$$
This is positive because $v_n<0$.

If approaching velocity is below the threshold, the target is zero or
position-bias limited. This prevents tiny impacts from repeatedly bouncing.

The material restitution for a pair is the larger value:
$$
e=\max(e_A,e_B).
$$

The test in `testRestitution` notes that a coefficient $e=0.5$ produces a
rebound height approximately $e^2h$, because rebound speed is $ev$ and
energy height is proportional to $v^2$.

### 9.3 Baumgarte-like Position Bias

Penetration is corrected at the velocity level instead of directly moving
bodies. For separation $s<0$, overlap is
$$
p=-s>0.
$$
The engine uses the desired separating velocity
$$
v_{\text{bias}}
=\beta\,\frac1{dt}\max(0,p-\text{linearSlop}),
$$
where $\beta$ is `baumgarte`.

The linear slop prevents the solver from spending energy correcting very small
penetrations. A chosen `baumgarte` of 0.2 means about 20 percent of the
remaining slop-free overlap is moved toward resolution per step.

For speculative separation $s>0$, the target is
$$
v_{\text{bias}}=-s/dt.
$$
This is negative and reduces closing velocity. Such a contact is allowed before
physical touching only to improve collision stability.

The target normal velocity is the maximum of restitution bias and position
bias:
$$
v_{\text{target}}
=\max(v_{\text{restitution}},v_{\text{position}}).
$$

## 10. Coulomb Friction

Relevant file: `physics2d/src/ContactSolver.cpp`

The code applies friction as an accumulated tangent impulse. Starting with
$$
\lambda_t=-M_t v_t,
$$
it updates and clamps the tangent impulse:
$$
J_t^{k+1}
=\operatorname{clamp}
\left(J_t^k+\lambda_t,
-\mu J_n,\,+\mu J_n\right).
$$
Here $J_n$ is the accumulated normal impulse and
$$
\mu=\sqrt{\mu_A\mu_B}
$$
is the geometric mean used for a pair.

This is Coulomb's friction law:
$$
\|\mathbf J_t\|\le\mu J_n.
$$
When the limit is reached, the impulse is saturated. The pair coefficient is
otherwise implementation-defined rather than a universal textbook mixing
rule.

## 11. Sequential-Impulse Solver

### 11.1 Solver Stages

`prepare` first computes all per-contact normal/tangent effective masses and
target velocities.

`warmStart` reapplies accumulated normal and tangent impulses:
$$
\mathbf v_A^-=\mathbf v_A^+ -m_A^{-1}\mathbf J,\qquad
\omega_A^-=\omega_A^+-I_A^{-1}(\mathbf r_A\times\mathbf J),
$$
$$
\mathbf v_B^-=\mathbf v_B^+ +m_B^{-1}\mathbf J,\qquad
\omega_B^-=\omega_B^++I_B^{-1}(\mathbf r_B\times\mathbf J).
$$

`solve` performs fixed iterations. In each iteration it resolves friction
first and then the normal constraint. Solving constraints sequentially means
each point is improved using the latest velocities produced by earlier
constraints.

This is a projected Gauss-Seidel-like sequential impulse method. It is
approximate for large stacks, unlike a true simultaneous solution of all
constraints.

### 11.2 Friction-before-Normal Ordering

The engine resolves tangent impulses before normal impulses because friction
depends on the current normal impulse clamp. Normal impulses can then be
applied last to enforce penetration separation.

### 11.3 Restitution Threshold

The normal target adds restitution only if:
$$
-v_n>\text{restitutionThreshold}.
$$
This produces realistic low-speed resting contacts by avoiding repeated
micro-bounces.

## 12. Center-of-Mass Motion and Composite Rigid Bodies

The public body origin and center of mass are handled together.

When shapes are attached to a dynamic body, the engine:

1. sums shape masses,
2. computes the mass-weighted center,
3. subtracts the center of mass offset from its body inertia,
4. moves the body's tracked center of mass to the new value,
5. converts the linear velocity from a body-origin velocity to center-of-mass
   velocity by preserving the velocity of the old center point.

The velocity update is
$$
\mathbf v_C=
\mathbf v_O+\omega\hat{\mathbf z}\times
(\mathbf r_C-\mathbf r_O).
$$

At body creation, shapes are often attached after the body origin is set.
The code compensates with:
$$
\mathbf v_{\text{new}}
=\mathbf v_{\text{old}}
+\omega\hat{\mathbf z}\times
(\mathbf r_C-\mathbf r_{\text{old}}).
$$

## 13. Energy and Conservation Checks

### 13.1 Translational and Rotational Kinetic Energy

A 2D rigid body has kinetic energy
$$
T=\frac12m\|\mathbf v_C\|^2+\frac12I_C\omega^2.
$$
The test `testImpulseAndSpin` computes exactly this quantity. A free body
subject to no force or torque conserves both linear and angular momentum and
should conserve kinetic energy in the absence of numerical/contact damping.

### 13.2 Angular Momentum

Angular momentum in 2D is
$$
L_z=I_C\omega+\sum_i(\mathbf r_i\times m_i\mathbf v_i).
$$
About the center of mass, a rigid body's intrinsic angular momentum is
$$
L_z=I_C\omega.
$$
An off-center impulse changes $\omega$ according to:
$$
I_C\omega_{\text{new}}
=I_C\omega_{\text{old}}
+\mathbf r\times\mathbf J.
$$

## 14. Rendering Interpolation and Rotation

Relevant file:

- `core/include/kinetic/core/Transform2.hpp`

Interpolation is not an additional physics integration method. It is used only
for rendering:
$$
\mathbf p(\alpha)=(1-\alpha)\mathbf p_n+\alpha\mathbf p_{n+1}.
$$

For rotations, the engine linearly blends $(c,s)$ and renormalizes:
$$
c'=(1-\alpha)c_n+\alpha c_{n+1},\qquad
s'=(1-\alpha)s_n+\alpha s_{n+1},
$$
$$
(c,s)=\frac{(c',s')}{\sqrt{c'^2+s'^2}}.
$$
This normalized interpolation is accurate for the small angles between adjacent
frames. It avoids an incorrect extrapolated or non-unit rotation vector.

## 15. Implementation and Scope Limitations

The following behavior is implemented in this engine but should not be
interpreted as a complete textbook treatment:

- Collision impulse constraints are solved by sequential impulses, not by a
  complete quadratic-programming contact solver.
- `World::step` is a fixed-step semi-implicit Euler integration loop.
- Polygon shapes must be convex and are limited to eight vertices.
- Concave shapes are represented by several convex shapes on one body.
- Resting, stacked, and edge-contact behavior depends on iteration count,
  slop, Baumgarte bias, float precision, and fixed timestep.
- The broad phase is a brute-force AABB test.
- Air drag is represented by configurable linear/angular damping rather than
  a fluid-dynamics force model.
- Sensors generate overlap events and do not resolve physical impulses.
- Shape filters control pair generation rather than physical response.
- 2D disk and polygon moments of inertia do not include the third dimension,
  thickness, or out-of-plane rotational inertia.

## 16. Source-to-Theory Index

| Source area | Classical mechanics section |
|---|---|
| `Vec2.hpp`, `Transform2.hpp` | Rigid transforms, 2D cross product, rotation matrices |
| `AABB.hpp` | Conservative bounding-volume overlap |
| `Body.hpp`, `BodyStore.hpp` | Rigid-body state and center of mass |
| `Geometry.cpp` | Polygon centroid, area moments, moment-of-inertia formulas |
| `World.cpp` integration | Newton-Euler equations, semi-implicit Euler, damping |
| `World.cpp` force/impulse API | $\tau=\mathbf r\times\mathbf F$, $\Delta v=m^{-1}J$, $\Delta\omega=I^{-1}r\times J$ |
| `Broadphase.hpp` | Candidate AABB overlap |
| `Narrowphase.cpp` | Circle and polygon collision geometry, SAT, clipping |
| `ContactManager.hpp` | Persistent feature contacts and warm starting |
| `ContactSolver.cpp` | Effective mass, restitution, position bias, Coulomb friction |
| `tests/physics2d_tests.cpp` | Numerical validation of mass, restitution, friction, impulses, conservation |
