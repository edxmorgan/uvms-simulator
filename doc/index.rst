UVMS Project Documentation
==========================

.. image:: graphic_abstract_2.jpg
   :alt: UVMS simulator and SimLab overview graphic
   :align: center
   :width: 100%

Start with :doc:`installation` and :doc:`userdoc` to run a simulation.
:doc:`simlab_overview` explains how the simulator, SimLab and model sources fit
together.

Source code
-----------

* Evaluation framework: `UVMS simulator <https://github.com/edxmorgan/uvms-simulator>`_
  and `SimLab <https://github.com/edxmorgan/uvms-simlab>`_.
* Controller library: `source revision used by the manuscript
  <https://github.com/edxmorgan/namor/tree/6234396c6e5c2efb001e4e8506e681ece3da4264>`_.
  The source revision is ``6234396c6e5c2efb001e4e8506e681ece3da4264``;
  the `repository <https://github.com/edxmorgan/namor>`_ provides its development history.

.. toctree::
   :maxdepth: 1
   :caption: Getting Started

   simlab_overview
   installation
   userdoc
   hil_setup

.. toctree::
   :maxdepth: 1
   :caption: Operation

   controls_and_menus
   environment_scenes
   sensors_and_perception
   replay_and_experiments

.. toctree::
   :maxdepth: 1
   :caption: Reference and Development

   services_and_interfaces
   developer_guide
   arm_ekf
   rl_training
   license

.. toctree::
   :maxdepth: 1
   :caption: Project Links

   GitHub: uvms-simulator <https://github.com/edxmorgan/uvms-simulator>
   GitHub: uvms-simlab <https://github.com/edxmorgan/uvms-simlab>
   Controller library: manuscript source <https://github.com/edxmorgan/namor/tree/6234396c6e5c2efb001e4e8506e681ece3da4264>
   GitHub: Floating-KinDyn-Graph <https://github.com/edxmorgan/Floating-KinDyn-Graph>
   GitHub: diff_uv <https://github.com/edxmorgan/diff_uv>
