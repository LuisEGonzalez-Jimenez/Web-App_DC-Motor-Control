# Sistema Web para la Simulación, Control y Monitoreo de un Motor DC mediante Comunicación BLE con ESP32 

El repositorio basicamente hereda mcuho del trabajo que viene de: 
<br>
https://github.com/LuisEGonzalez-Jimenez/Pedagogical-DC-Motor-Prototype .
<br>
En este repositorio basicamente codificamos una pagina web a traves de Html, js y python para poder llegar a controlar una arduino que tiene la misma estructura que el repo del predesor. 

## future notes / documentation
python -m http.server 5000
<br>
Abre el buscador y busca localhost:5000
<br>
Por el momento los unicos buscadores que funcionan es edge y chrome, ya que por el momento firefox no soporta BLE a traves del buscador.


## future notes / documentation
* console.logs dont work because the pyscript kinda steals the console and thus whenever we attempt to console log anything we cant but prints in the pyscript work.
* thus if you want to debug use console.warns("text");


## commit structure
3.1 topic <br>
[Number of iteration/week].[task] [description]<br>

Number of iteration/week = it is technically off by a lot, as the number 3 represents a chunk of week 5 and 6. cycles from thursday to thursday. <br>

Task = Just the number of task within the week, according to the kanban <br>

Description = just a short description of the task pushed



### to do
* save y load
* duty show it off
* hecharle un ojo a c++ (important) so we can change it on the go.


identification comparason.
we see the difference in results, as in what i predicted and what actually came out

FPE and fit estimation, add description to FPE 
teacher there is a library that
